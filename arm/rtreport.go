package arm

import (
	"context"
	"encoding/binary"
	"fmt"
	"math"
	"net"
	"strconv"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/logging"
)

// Port 30000 ("real-time") pushes the controller's commanded and measured
// joint state every 4 ms on firmware V2.1.0 and later. Unlike the rich report,
// nothing in the module's control path reads it; it exists for telemetry, so
// losing it must never affect motion. The SDK calls this port RT; its "real"
// report type is a different port, 30003, which carries measured joint angles
// and torque but no targets, velocities or controller timestamp.
const defaultRTReportPort = 30000

// Byte offsets into a real-time report packet, counted from the start of the
// 4-byte length prefix. They match the xArm Python SDK's
// _Report30000DataStructure (xarm/core/utils/report.py). Each joint array is
// seven little-endian float32 values, whatever the arm's DOF; angles are in
// radians.
const (
	rtOffsetTimestamp = 4  // controller clock in microseconds; big-endian uint64
	rtOffsetStateMode = 12 // low nibble state, high nibble mode
	rtOffsetCmdNum    = 13 // big-endian uint16
	rtOffsetTargetPos = 32
	rtOffsetTargetVel = 60
	rtOffsetTargetAcc = 88
	rtOffsetActualPos = 116
	rtOffsetActualVel = 144
	rtOffsetActualAcc = 172
	rtOffsetCurrent   = 200
	rtOffsetTorque    = 228
	rtMinLength       = rtOffsetTorque + rtJointArraySize
	// Packets are 784 bytes on current firmware; the SDK's layout continues
	// past the joint arrays with TCP, force-torque and GPIO fields we don't read.
	rtMaxLength = 4096

	rtJoints         = 7
	rtJointArraySize = 4 * rtJoints
)

// rtSample is one decoded real-time report packet. It is a fixed-size value
// so the reader can send copies on a channel without allocating.
//
// In servo mode the targets are the last setpoint the module sent, held until
// the next one, so TargetPos is a staircase. TargetVel and TargetAcc are not
// documented for servo mode and should not be read as the controller's plan.
type rtSample struct {
	ControllerUS uint64    // controller clock, microseconds
	HostRecv     time.Time // when the packet was read on this host
	State, Mode  byte
	CmdNum       uint16

	TargetPos, TargetVel, TargetAcc [rtJoints]float32
	ActualPos, ActualVel, ActualAcc [rtJoints]float32
	Current, Torque                 [rtJoints]float32
}

// decodeRT parses a real-time report packet, length prefix included, into out.
// It rejects the same out-of-range state and mode values decodeRich does,
// since they mean the stream is misframed.
func decodeRT(pkt []byte, out *rtSample) error {
	if len(pkt) < rtMinLength {
		return fmt.Errorf("real-time report is %d bytes, need at least %d", len(pkt), rtMinLength)
	}
	state, mode := pkt[rtOffsetStateMode]&0x0F, pkt[rtOffsetStateMode]>>4
	if state > 9 || mode > 11 {
		return fmt.Errorf("real-time report has out-of-range fields (state=%d mode=%d)", state, mode)
	}
	out.ControllerUS = binary.BigEndian.Uint64(pkt[rtOffsetTimestamp:])
	out.State, out.Mode = state, mode
	out.CmdNum = binary.BigEndian.Uint16(pkt[rtOffsetCmdNum:])
	decodeJoints(pkt, rtOffsetTargetPos, &out.TargetPos)
	decodeJoints(pkt, rtOffsetTargetVel, &out.TargetVel)
	decodeJoints(pkt, rtOffsetTargetAcc, &out.TargetAcc)
	decodeJoints(pkt, rtOffsetActualPos, &out.ActualPos)
	decodeJoints(pkt, rtOffsetActualVel, &out.ActualVel)
	decodeJoints(pkt, rtOffsetActualAcc, &out.ActualAcc)
	decodeJoints(pkt, rtOffsetCurrent, &out.Current)
	decodeJoints(pkt, rtOffsetTorque, &out.Torque)
	return nil
}

func decodeJoints(pkt []byte, off int, out *[rtJoints]float32) {
	for i := range out {
		out[i] = math.Float32frombits(binary.LittleEndian.Uint32(pkt[off+4*i:]))
	}
}

// rtStream reads the real-time report port in a background goroutine and
// sends each decoded sample on the channel samples returns. It never waits on
// that channel: a sample that arrives while it is full is dropped and counted,
// so a consumer that falls behind loses samples but never holds up the reader,
// and the reader keeps draining the socket so the controller is never pushed
// back on. It keeps no latest value.
//
// The stream owns the channel: it is the only sender, and close closes it
// after the reader has exited, so a consumer can range over it until the
// stream is closed. The move logger is the only consumer and reads it for the
// life of the arm, so the samples that end one move and start the next both
// reach it.
type rtStream struct {
	ch        chan rtSample
	drops     atomic.Uint64
	conn      *reportConn
	closeOnce sync.Once
}

// newRTStream connects to the real-time report port at addr and sends samples
// on a channel that buffers up to buf of them, until close is called. A failed first
// connection is logged rather than returned, and the stream keeps retrying in
// the background, so an older controller without this port costs a warning
// and nothing else.
func newRTStream(ctx context.Context, addr string, buf int, logger logging.Logger) *rtStream {
	s := &rtStream{ch: make(chan rtSample, buf)}
	s.conn = &reportConn{
		name:         "real-time report",
		addr:         addr,
		logger:       logger,
		minLen:       rtMinLength,
		maxLen:       rtMaxLength,
		onPacket:     s.handlePacket,
		staleAfter:   reportStaleAfter,
		retryInitial: reportRetryInitial,
		retryCeiling: reportRetryCeiling,
	}
	//nolint:errcheck // with mustConnect unset, start logs a failed dial and never returns an error
	_ = s.conn.start(ctx, false)
	return s
}

// samples returns the channel decoded samples arrive on. close closes it once
// the reader has exited, so a consumer can range over it.
func (s *rtStream) samples() <-chan rtSample { return s.ch }

// handlePacket runs on the reader goroutine. The send must never block: close
// waits for this goroutine to exit before closing the channel, and a blocked
// send would also stop the reader draining the socket.
func (s *rtStream) handlePacket(pkt []byte) error {
	var smp rtSample
	if err := decodeRT(pkt, &smp); err != nil {
		return err
	}
	smp.HostRecv = time.Now()
	select {
	case s.ch <- smp:
	default:
		s.drops.Add(1)
	}
	return nil
}

// Drops returns how many samples were dropped because the channel was full.
func (s *rtStream) Drops() uint64 {
	if s == nil {
		return 0
	}
	return s.drops.Load()
}

// close stops the background goroutine, waits for it to exit, then closes the
// channel. Samples already in it can still be received; a range over it ends
// once they are drained. Safe to call on a nil stream, more than once, and from several
// goroutines.
func (s *rtStream) close() {
	if s == nil {
		return
	}
	s.conn.close()
	s.closeOnce.Do(func() { close(s.ch) })
}

func rtReportAddr(host string) string {
	return net.JoinHostPort(host, strconv.Itoa(defaultRTReportPort))
}
