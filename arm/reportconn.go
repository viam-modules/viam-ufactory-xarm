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

const (
	reportLengthSize = 4 // big-endian packet length, counted in the packet
	// reportStaleAfter is how long a connection may go silent before it is
	// dropped. Every report port sends several packets a second.
	reportStaleAfter = 2 * time.Second
	// The command socket on the same host is already up, so a dial succeeds
	// or is refused almost at once.
	reportDialTimeout  = time.Second
	reportRetryInitial = 500 * time.Millisecond
	reportRetryCeiling = 10 * time.Second
)

// reportConn reads length-prefixed packets from one controller report port in
// the background, reconnecting with backoff, and hands each to onPacket.
//
// Packets are read into one reused buffer, so onPacket must not keep pkt after
// it returns.
type reportConn struct {
	name   string // for log messages, e.g. "controller report"
	addr   string
	logger logging.Logger

	minLen, maxLen int
	// onPacket runs on the reader goroutine, so it must return quickly. An
	// error drops the connection and redials.
	onPacket func(pkt []byte) error

	staleAfter                 time.Duration
	retryInitial, retryCeiling time.Duration

	buf []byte

	cancel context.CancelFunc
	done   chan struct{} // closed when run returns
}

// start dials the port and streams from it until close. If mustConnect is set
// a failed first dial is returned; otherwise it is logged and retried.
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

// close stops the background goroutine and waits for it to exit. Safe on a nil
// or unstarted connection and more than once.
func (c *reportConn) close() {
	if c == nil || c.cancel == nil {
		return
	}
	c.cancel()
	<-c.done
}

// run streams from conn and reconnects with backoff until ctx is cancelled.
// Only losing a working connection warns, so a controller that stays down
// doesn't flood the logs.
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
// reports whether any packet was handled.
func (c *reportConn) stream(ctx context.Context, conn net.Conn) (gotPacket bool, err error) {
	defer func() { _ = conn.Close() }() //nolint:errcheck // read-only socket; nothing to recover on close
	// Closing on cancel unblocks the read.
	stop := context.AfterFunc(ctx, func() { _ = conn.Close() }) //nolint:errcheck
	defer stop()

	for {
		// Detects a controller that stops sending without closing the socket.
		if err = conn.SetReadDeadline(time.Now().Add(c.staleAfter)); err != nil {
			return gotPacket, err
		}
		var pkt []byte
		if pkt, err = readPacket(conn, c.buf, c.minLen, c.maxLen); err != nil {
			return gotPacket, err
		}
		// A decode failure means lost framing, so reconnect.
		if err = c.onPacket(pkt); err != nil {
			return gotPacket, err
		}
		if !gotPacket {
			c.logger.Debugf("%s stream on %s connected", c.name, c.addr)
		}
		gotPacket = true
	}
}

// readPacket reads one packet, length prefix included, into buf, which must
// hold maxLen bytes. The prefix is big-endian; the payload is little-endian.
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
