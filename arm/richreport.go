package arm

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"math"
	"net"
	"strconv"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/logging"
)

// Port 30002 ("rich") carries the most fields of any report port, including
// configuration such as the TCP payload that port 502 has no register for. The
// control path needs it, so the arm does not configure without it.
const (
	defaultRichPort = 30002
	// richStaleAfter is how long the stream may go silent before it is dropped
	// and how old a packet may be before readers stop trusting it. Packets
	// arrive every 200 ms.
	richStaleAfter = 2 * time.Second
	// richFirstTimeout bounds how long startup waits for the first packet on
	// a connection that is already open.
	richFirstTimeout = time.Second
	richPollInterval = 50 * time.Millisecond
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

	conn *reportConn
}

// newRichStream connects to the rich report port at addr and streams from it
// until close is called. The first connection is made before returning, so a
// wrong host or a blocked port fails construction at once instead of showing
// up later as missing data.
func newRichStream(ctx context.Context, addr string, logger logging.Logger) (*richStream, error) {
	s := &richStream{
		addr:         addr,
		logger:       logger,
		staleAfter:   richStaleAfter,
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
	s.conn = &reportConn{
		name:         "controller report",
		addr:         s.addr,
		logger:       s.logger,
		minLen:       richMinLength,
		maxLen:       richMaxLength,
		onPacket:     s.handlePacket,
		staleAfter:   s.staleAfter,
		retryInitial: s.retryInitial,
		retryCeiling: s.retryCeiling,
	}
	return s.conn.start(ctx, true)
}

// close stops the background goroutine and waits for it to exit, so nothing
// logs or holds a socket after the arm is closed. Safe to call on a nil
// stream and more than once.
func (s *richStream) close() {
	if s == nil {
		return
	}
	s.conn.close()
}

func (s *richStream) handlePacket(pkt []byte) error {
	r, err := decodeRich(pkt)
	if err != nil {
		return err
	}
	s.store(r)
	return nil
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

// decodeRich parses a rich report packet, length prefix included. Like the
// Python SDK it rejects out-of-range values, which mean a misframed packet.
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
