package arm

import (
	"context"
	"encoding/binary"
	"fmt"
	"io"
	"net"
	"time"

	"go.viam.com/rdk/logging"
)

// The controller pushes a status packet on each of its report ports to every
// connected client; nothing is sent to it. UFACTORY calls all of these ports
// report ports, and so does this package: names prefixed report cover what
// they all share, such as the transport in this file. Names prefixed rich are
// specific to port 30002, and names prefixed rt to the real-time report on
// port 30000.
const (
	reportLengthSize = 4 // big-endian packet length, counted in the packet
	// reportStaleAfter is how long a connection may go silent before it is
	// dropped. richStream also uses it to bound how old the latest packet
	// may be before readers stop trusting it. Every report port sends several
	// packets a second, so a gap this long means the stream is down.
	reportStaleAfter = 2 * time.Second
	// The report ports are on the same host as the command socket, which is
	// already connected by the time a stream starts, so a dial either succeeds
	// or is refused almost at once.
	reportDialTimeout  = time.Second
	reportRetryInitial = 500 * time.Millisecond
	reportRetryCeiling = 10 * time.Second
)

// reportConn keeps a connection to one controller report port open in a
// background goroutine and hands every length-prefixed packet to onPacket. It
// owns the transport shared by all report ports: dialing, reconnecting with
// backoff, framing, and the read deadline that detects a silent controller.
// What a packet means is up to onPacket.
//
// Packets are read into one buffer reused for the life of the connection, so a
// stream at the controller's full rate does not allocate per packet. onPacket
// must therefore not keep pkt, or any slice of it, after it returns.
type reportConn struct {
	name   string // for log messages, e.g. "controller report"
	addr   string
	logger logging.Logger

	minLen, maxLen int
	// onPacket runs on the reader goroutine, so it must return quickly: the
	// controller keeps sending while it runs. An error means the stream has
	// lost its framing, and the connection is dropped and redialed.
	onPacket func(pkt []byte) error

	staleAfter                 time.Duration
	retryInitial, retryCeiling time.Duration

	buf []byte

	cancel context.CancelFunc
	done   chan struct{} // closed when run returns
}

// start dials the port and streams from it until close is called. If
// mustConnect is set, a failed first dial is returned and nothing is started;
// otherwise it is logged and the background goroutine keeps retrying.
func (c *reportConn) start(ctx context.Context, mustConnect bool) error {
	conn, err := c.dial(ctx)
	if err != nil {
		if mustConnect {
			return fmt.Errorf("cannot connect to the %s port %s: %w", c.name, c.addr, err)
		}
		c.logger.Warnf("cannot connect to the %s port %s, retrying in the background: %v", c.name, c.addr, err)
		conn = nil
	}
	c.buf = make([]byte, c.maxLen)
	runCtx, cancel := context.WithCancel(context.Background())
	c.cancel = cancel
	c.done = make(chan struct{})
	go func() {
		defer close(c.done)
		c.run(runCtx, conn)
	}()
	return nil
}

func (c *reportConn) dial(ctx context.Context) (net.Conn, error) {
	ctx, cancel := context.WithTimeout(ctx, reportDialTimeout)
	defer cancel()
	var d net.Dialer
	return d.DialContext(ctx, "tcp", c.addr)
}

// close stops the background goroutine and waits for it to exit, so nothing
// logs or holds a socket afterwards. Safe to call on a nil or unstarted
// connection and more than once.
func (c *reportConn) close() {
	if c == nil || c.cancel == nil {
		return
	}
	c.cancel()
	<-c.done
}

// run streams from conn, then reconnects with exponential backoff until ctx is
// cancelled. A controller reboot drops the connection, so reconnecting is the
// normal path, not an exceptional one. Only losing a working connection is a
// warning; retries stay at debug so a controller that stays down doesn't flood
// the logs.
func (c *reportConn) run(ctx context.Context, conn net.Conn) {
	backoff := c.retryInitial
	for {
		if conn != nil {
			gotPacket, err := c.stream(ctx, conn)
			if ctx.Err() != nil {
				return
			}
			if gotPacket {
				c.logger.Warnf("%s stream on %s dropped, reconnecting: %v", c.name, c.addr, err)
				backoff = c.retryInitial
			} else {
				c.logger.Debugf("%s stream on %s failed: %v", c.name, c.addr, err)
			}
		}

		select {
		case <-ctx.Done():
			return
		case <-time.After(backoff):
		}
		backoff = min(2*backoff, c.retryCeiling)

		var err error
		if conn, err = c.dial(ctx); err != nil {
			conn = nil
			c.logger.Debugf("reconnecting %s stream on %s: %v", c.name, c.addr, err)
		}
	}
}

// stream reads packets from conn until it fails, then closes it. gotPacket
// reports whether at least one packet was handled, which run uses to tell a
// dropped connection from one that never delivered anything.
func (c *reportConn) stream(ctx context.Context, conn net.Conn) (gotPacket bool, err error) {
	defer func() { _ = conn.Close() }() //nolint:errcheck // read-only socket; nothing to recover on close
	// Unblock the read below as soon as the stream is closed.
	stop := context.AfterFunc(ctx, func() { _ = conn.Close() }) //nolint:errcheck
	defer stop()

	for {
		// A controller that stops sending without closing the socket would
		// otherwise leave the stream blocked on a dead connection forever.
		if err = conn.SetReadDeadline(time.Now().Add(c.staleAfter)); err != nil {
			return gotPacket, err
		}
		var pkt []byte
		if pkt, err = readPacket(conn, c.buf, c.minLen, c.maxLen); err != nil {
			return gotPacket, err
		}
		// A packet that fails to decode means the stream has lost its framing,
		// so reconnect rather than keep reading at the wrong offset.
		if err = c.onPacket(pkt); err != nil {
			return gotPacket, err
		}
		if !gotPacket {
			gotPacket = true
			c.logger.Debugf("%s stream on %s connected", c.name, c.addr)
		}
	}
}

// readPacket reads one length-prefixed packet, prefix included, into buf and
// returns the filled part of it. buf must hold at least maxLen bytes. The
// length is big-endian, unlike the little-endian values inside the packet.
func readPacket(r io.Reader, buf []byte, minLen, maxLen int) ([]byte, error) {
	if _, err := io.ReadFull(r, buf[:reportLengthSize]); err != nil {
		return nil, err
	}
	n := int(binary.BigEndian.Uint32(buf))
	if n < minLen || n > maxLen {
		return nil, fmt.Errorf("report length %d outside [%d, %d]", n, minLen, maxLen)
	}
	if _, err := io.ReadFull(r, buf[reportLengthSize:n]); err != nil {
		return nil, err
	}
	return buf[:n], nil
}
