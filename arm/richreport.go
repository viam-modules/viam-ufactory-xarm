package arm

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"net"
	"strconv"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/logging"
)

// The controller pushes a status packet on each of its report ports to every
// connected client; nothing is sent to it. Port 30002 ("rich") carries the
// most fields, including configuration such as the TCP payload that the
// command socket on port 502 has no register to read.
//
// Names prefixed rich are specific to port 30002. Names prefixed report cover
// what every report port shares: framing, connection handling and controller
// states.
const (
	defaultRichPort = 30002
	// reportStaleAfter bounds how old the latest packet may be before readers
	// stop trusting it, and how long a connection may go silent before it is
	// dropped. The controller pushes several packets a second, so a gap this
	// long means the stream is down.
	reportStaleAfter = 2 * time.Second
	// The report port is on the same host as the command socket, which is
	// already connected by the time the stream starts, so a dial either
	// succeeds or is refused almost at once.
	reportDialTimeout = time.Second
	// richFirstTimeout bounds how long startup waits for the first packet on
	// a connection that is already open.
	richFirstTimeout   = time.Second
	reportRetryInitial = 500 * time.Millisecond
	reportRetryCeiling = 10 * time.Second
	richPollInterval   = 50 * time.Millisecond
	// richConfirmTimeout bounds how long a caller waits for the rich report
	// to reflect a command it just sent. Packets arrive every 200 ms, so this
	// covers one missed packet, one sent just before the command took effect,
	// and a poll interval. On hardware the rich report showed a mode change within
	// 50-201 ms.
	richConfirmTimeout = 500 * time.Millisecond
)

// Byte offsets into a rich report packet, counted from the start of the
// 4-byte length prefix. They match the xArm Python SDK's report parser
// (xarm/x3/base.py, __handle_report_normal, which the rich parser runs first).
const (
	reportLengthSize     = 4
	richOffsetStateMode  = 4  // low nibble state, high nibble mode
	richOffsetCmdNum     = 5  // queued commands; big-endian uint16
	richOffsetBrake      = 87 // bit n set: joint n+1's brake is released
	richOffsetEnable     = 88 // bit n set: joint n+1's servo is enabled
	richOffsetErrorCode  = 89
	richOffsetWarnCode   = 90
	richOffsetTCPLoad    = 115 // mass kg, then center of gravity x, y, z mm; 4 x float32
	richOffsetCollisSens = 131
	richOffsetTeachSens  = 132
	richMinLength        = 133
	// Rich packets are about 600 bytes on current firmware; anything far larger
	// means the stream is not framed where we think it is.
	richMaxLength = 4096
)

var errNoReport = errors.New("no controller report received yet")

// reportedTCPLoad is the payload the controller is currently compensating for,
// whichever source set it: UFACTORY Studio, the saved controller config, or a
// SetLoadParam call.
type reportedTCPLoad struct {
	MassKg float64
	// CenterOfGravityMM is relative to the flange in the tool frame. Firmware
	// older than 0.2.1 reported metres; no arm this module supports runs it.
	CenterOfGravityMM r3.Vector
}

// Motion states the controller reports; 3 is paused, 4 stopped, and 5 and up
// not ready. Mode values are the ones setMotionMode sends.
const (
	reportStateMoving   = 1
	reportStateSleeping = 2 // idle and ready for the next command
)

// richReport is the part of a rich report packet the module decodes.
type richReport struct {
	State     byte
	Mode      byte
	CmdNum    uint16
	ErrorCode byte
	WarnCode  byte
	// BrakeMask and EnableMask hold one bit per joint, joint 1 in bit 0.
	BrakeMask  byte
	EnableMask byte
	TCPLoad    reportedTCPLoad
}

// readyForMotion reports whether the arm accepts motion commands: it is moving
// or idle rather than paused, stopped or not ready (state 5 and up), and the
// first axes joints all have their servo enabled and brake released. This is
// the Python SDK's is_ready check, minus its allowance for state 3, since a
// paused arm ignores motion commands until it is set back to state 0.
func (r richReport) readyForMotion(axes int) bool {
	if r.State != 0 && r.State != reportStateMoving && r.State != reportStateSleeping {
		return false
	}
	want := byte(1<<axes - 1)
	return r.BrakeMask&want == want && r.EnableMask&want == want
}

// richStream keeps a connection to the rich report port open in a
// background goroutine and holds the most recent packet.
//
// To expose another rich report field, decode it in decodeRich and add a reader
// that goes through latestReport, like tcpLoad. Readers never touch the
// network, so they are cheap to call from any code path.
type richStream struct {
	addr   string
	logger logging.Logger

	// staleAfter and the retry bounds are fields so tests can shrink them.
	staleAfter                 time.Duration
	retryInitial, retryCeiling time.Duration

	mu       sync.RWMutex
	latest   richReport
	received time.Time // zero until the first packet

	cancel context.CancelFunc
	done   chan struct{} // closed when run returns
}

// newRichStream connects to the rich report port at addr and streams from it
// until close is called. The first connection is made before returning, so a
// wrong host or a blocked port fails construction at once instead of showing
// up later as missing data.
func newRichStream(ctx context.Context, addr string, logger logging.Logger) (*richStream, error) {
	s := &richStream{
		addr:         addr,
		logger:       logger,
		staleAfter:   reportStaleAfter,
		retryInitial: reportRetryInitial,
		retryCeiling: reportRetryCeiling,
	}
	if err := s.start(ctx); err != nil {
		return nil, err
	}
	return s, nil
}

// start makes the first connection and hands it to the background goroutine.
func (s *richStream) start(ctx context.Context) error {
	conn, err := s.dial(ctx)
	if err != nil {
		return fmt.Errorf("cannot connect to the controller report port %s: %w", s.addr, err)
	}
	runCtx, cancel := context.WithCancel(context.Background())
	s.cancel = cancel
	s.done = make(chan struct{})
	go func() {
		defer close(s.done)
		s.run(runCtx, conn)
	}()
	return nil
}

func (s *richStream) dial(ctx context.Context) (net.Conn, error) {
	ctx, cancel := context.WithTimeout(ctx, reportDialTimeout)
	defer cancel()
	var d net.Dialer
	return d.DialContext(ctx, "tcp", s.addr)
}

// close stops the background goroutine and waits for it to exit, so nothing
// logs or holds a socket after the arm is closed. Safe to call on a nil
// stream and more than once.
func (s *richStream) close() {
	if s == nil {
		return
	}
	s.cancel()
	<-s.done
}

// run streams from conn, then reconnects with exponential backoff until ctx is
// cancelled. A controller reboot drops the connection, so reconnecting is the
// normal path, not an exceptional one. Only losing a working connection is a
// warning; retries stay at debug so a controller that stays down doesn't flood
// the logs.
func (s *richStream) run(ctx context.Context, conn net.Conn) {
	backoff := s.retryInitial
	for {
		if conn != nil {
			gotPacket, err := s.stream(ctx, conn)
			if ctx.Err() != nil {
				return
			}
			if gotPacket {
				s.logger.Warnf("controller report stream on %s dropped, reconnecting: %v", s.addr, err)
				backoff = s.retryInitial
			} else {
				s.logger.Debugf("controller report stream on %s failed: %v", s.addr, err)
			}
		}

		select {
		case <-ctx.Done():
			return
		case <-time.After(backoff):
		}
		backoff = min(2*backoff, s.retryCeiling)

		var err error
		if conn, err = s.dial(ctx); err != nil {
			conn = nil
			s.logger.Debugf("reconnecting controller report stream on %s: %v", s.addr, err)
		}
	}
}

// stream reads packets from conn until it fails, then closes it. gotPacket
// reports whether at least one packet was stored, which run uses to tell a
// dropped connection from one that never delivered anything.
func (s *richStream) stream(ctx context.Context, conn net.Conn) (gotPacket bool, err error) {
	defer func() { _ = conn.Close() }() //nolint:errcheck // read-only socket; nothing to recover on close
	// Unblock the read below as soon as the stream is closed.
	stop := context.AfterFunc(ctx, func() { _ = conn.Close() }) //nolint:errcheck
	defer stop()

	for {
		// A controller that stops sending without closing the socket would
		// otherwise leave the stream blocked on a dead connection forever.
		if err = conn.SetReadDeadline(time.Now().Add(s.staleAfter)); err != nil {
			return gotPacket, err
		}
		var pkt []byte
		if pkt, err = readReportPacket(conn); err != nil {
			return gotPacket, err
		}
		// A packet that fails to decode means the stream has lost its framing,
		// so reconnect rather than keep reading at the wrong offset.
		var r richReport
		if r, err = decodeRich(pkt); err != nil {
			return gotPacket, err
		}
		s.store(r)
		if !gotPacket {
			gotPacket = true
			s.logger.Debugf("controller report stream on %s connected", s.addr)
		}
	}
}

func (s *richStream) store(r richReport) {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.latest = r
	s.received = time.Now()
}

// waitForFirstReport waits up to timeout for a fresh packet, so callers right
// after startup don't see errNoReport while the first packet is in flight.
func (s *richStream) waitForFirstReport(ctx context.Context, timeout time.Duration) error {
	_, err := s.waitForReport(ctx, time.Time{}, timeout, nil)
	return err
}

// waitForReport waits up to timeout for a fresh packet received after since
// for which ok returns true; a nil ok accepts any packet. It returns the last
// packet it saw along with the error on timeout, so callers can log what the
// controller reported instead.
//
// Packets arrive a few times a second, so a packet received just after since
// may have been sent just before it. Callers that wait on the effect of a
// command they sent should pass ok rather than trust the first packet.
func (s *richStream) waitForReport(
	ctx context.Context, since time.Time, timeout time.Duration, ok func(richReport) bool,
) (richReport, error) {
	if s == nil {
		return richReport{}, errNoReport
	}
	ctx, cancel := context.WithTimeout(ctx, timeout)
	defer cancel()
	t := time.NewTicker(richPollInterval)
	defer t.Stop()
	var last richReport
	for {
		r, received, err := s.snapshot()
		if err == nil {
			last = r
			switch {
			case !received.After(since):
				err = fmt.Errorf("no controller report since %v", since.Format(time.StampMilli))
			case ok != nil && !ok(r):
				err = errors.New("controller report does not match yet")
			default:
				return r, nil
			}
		}
		select {
		case <-ctx.Done():
			return last, fmt.Errorf("waiting for a controller report: %w (%w)", err, ctx.Err())
		case <-t.C:
		}
	}
}

// latestReport returns a copy of the most recent packet, or an error if there
// is none fresh enough to trust.
func (s *richStream) latestReport() (richReport, error) {
	r, _, err := s.snapshot()
	return r, err
}

// snapshot returns a copy of the most recent packet and when it arrived, or an
// error if there is none fresh enough to trust. Every reader goes through it
// so locking and staleness are handled in one place.
//
// Each call copies the whole richReport under the read lock, even when
// the reader needs one field. That is cheap while the struct holds a few
// fields; if readers become frequent or it grows (joint arrays, GPIO states),
// switch readers to copying only their field while holding the lock.
func (s *richStream) snapshot() (richReport, time.Time, error) {
	if s == nil {
		return richReport{}, time.Time{}, errNoReport
	}
	s.mu.RLock()
	defer s.mu.RUnlock()
	if s.received.IsZero() {
		return richReport{}, time.Time{}, errNoReport
	}
	if age := time.Since(s.received); age > s.staleAfter {
		return richReport{}, time.Time{}, fmt.Errorf("latest controller report is %v old", age.Round(time.Millisecond))
	}
	return s.latest, s.received, nil
}

// tcpLoad returns the payload the controller is currently compensating for.
func (s *richStream) tcpLoad() (reportedTCPLoad, error) {
	r, err := s.latestReport()
	if err != nil {
		return reportedTCPLoad{}, err
	}
	return r.TCPLoad, nil
}

// readReportPacket reads one length-prefixed packet, prefix included. The
// length is big-endian, unlike the little-endian values inside the packet.
func readReportPacket(r io.Reader) ([]byte, error) {
	var prefix [reportLengthSize]byte
	if _, err := io.ReadFull(r, prefix[:]); err != nil {
		return nil, err
	}
	n := binary.BigEndian.Uint32(prefix[:])
	if n < richMinLength || n > richMaxLength {
		return nil, fmt.Errorf("report length %d outside [%d, %d]", n, richMinLength, richMaxLength)
	}
	pkt := make([]byte, n)
	copy(pkt, prefix[:])
	if _, err := io.ReadFull(r, pkt[reportLengthSize:]); err != nil {
		return nil, err
	}
	return pkt, nil
}

// decodeRich parses a packet from readReportPacket. It rejects the same
// out-of-range values the Python SDK does, since those mean a misframed or
// corrupt packet rather than a real controller state.
func decodeRich(pkt []byte) (richReport, error) {
	if len(pkt) < richMinLength {
		return richReport{}, fmt.Errorf("report is %d bytes, need at least %d", len(pkt), richMinLength)
	}
	r := richReport{
		State:      pkt[richOffsetStateMode] & 0x0F,
		Mode:       pkt[richOffsetStateMode] >> 4,
		CmdNum:     binary.BigEndian.Uint16(pkt[richOffsetCmdNum:]),
		ErrorCode:  pkt[richOffsetErrorCode],
		WarnCode:   pkt[richOffsetWarnCode],
		BrakeMask:  pkt[richOffsetBrake],
		EnableMask: pkt[richOffsetEnable],
		TCPLoad: reportedTCPLoad{
			MassKg: richFloat32(pkt, richOffsetTCPLoad),
			CenterOfGravityMM: r3.Vector{
				X: richFloat32(pkt, richOffsetTCPLoad+4),
				Y: richFloat32(pkt, richOffsetTCPLoad+8),
				Z: richFloat32(pkt, richOffsetTCPLoad+12),
			},
		},
	}
	if r.State > 9 || r.Mode > 11 || pkt[richOffsetCollisSens] > 5 || pkt[richOffsetTeachSens] > 5 {
		return richReport{}, fmt.Errorf("report has out-of-range fields (state=%d mode=%d collision_sens=%d teach_sens=%d)",
			r.State, r.Mode, pkt[richOffsetCollisSens], pkt[richOffsetTeachSens])
	}
	return r, nil
}

func richFloat32(pkt []byte, off int) float64 {
	return float64(math.Float32frombits(binary.LittleEndian.Uint32(pkt[off : off+4])))
}

func richAddr(host string) string {
	return net.JoinHostPort(host, strconv.Itoa(defaultRichPort))
}
