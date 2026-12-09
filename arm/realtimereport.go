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

// Port 30000 pushes commanded and measured joint state every 4 ms (firmware
// V2.1.0+). Only telemetry reads it, so losing it must never affect motion.
// The SDK calls it RT; its "real" report is port 30003, which has no targets.
const defaultRealtimeReportPort = 30000

// realtimeStaleAfter is how long the stream may go silent before it is
// dropped. It is its own constant so it can be tuned apart from richStaleAfter.
const realtimeStaleAfter = 2 * time.Second

// Offsets into a real-time packet, counted from the length prefix, per the xArm
// Python SDK's _Report30000DataStructure (xarm/core/utils/report.py). Each
// joint array is seven little-endian float32s whatever the DOF; angles in radians.
const (
	realtimeOffsetTimestamp = 4  // controller clock in microseconds; big-endian uint64
	realtimeOffsetStateMode = 12 // low nibble state, high nibble mode
	realtimeOffsetCmdNum    = 13 // big-endian uint16
	realtimeOffsetTargetPos = 32
	realtimeOffsetTargetVel = 60
	realtimeOffsetTargetAcc = 88
	realtimeOffsetActualPos = 116
	realtimeOffsetActualVel = 144
	realtimeOffsetActualAcc = 172
	realtimeOffsetCurrent   = 200
	realtimeOffsetTorque    = 228
	realtimeMinLength       = realtimeOffsetTorque + realtimeJointArraySize
	// Current firmware sends 784 bytes; we don't read past the joint arrays.
	realtimeMaxLength = 4096

	realtimeJoints         = 7
	realtimeJointArraySize = 4 * realtimeJoints
)

// realtimeSample is one decoded real-time packet.
//
// In servo mode the targets are the last setpoint sent, held until the next,
// so TargetPos is a staircase. TargetVel and TargetAcc are undocumented there.
type realtimeSample struct {
	ControllerUS uint64    // controller clock, microseconds
	HostRecv     time.Time // when the packet was read on this host
	State, Mode  byte
	CmdNum       uint16

	TargetPos, TargetVel, TargetAcc [realtimeJoints]float32
	ActualPos, ActualVel, ActualAcc [realtimeJoints]float32
	Current, Torque                 [realtimeJoints]float32
}

// decodeRealtime parses a real-time packet, length prefix included, into out.
// Out-of-range state or mode means the stream is misframed.
func decodeRealtime(pkt []byte, out *realtimeSample) error {
	if len(pkt) < realtimeMinLength {
		return fmt.Errorf("real-time report is %d bytes, need at least %d", len(pkt), realtimeMinLength)
	}
	state, mode := pkt[realtimeOffsetStateMode]&0x0F, pkt[realtimeOffsetStateMode]>>4
	if state > 9 || mode > 11 {
		return fmt.Errorf("real-time report has out-of-range fields (state=%d mode=%d)", state, mode)
	}
	out.ControllerUS = binary.BigEndian.Uint64(pkt[realtimeOffsetTimestamp:])
	out.State, out.Mode = state, mode
	out.CmdNum = binary.BigEndian.Uint16(pkt[realtimeOffsetCmdNum:])
	decodeJoints(pkt, realtimeOffsetTargetPos, &out.TargetPos)
	decodeJoints(pkt, realtimeOffsetTargetVel, &out.TargetVel)
	decodeJoints(pkt, realtimeOffsetTargetAcc, &out.TargetAcc)
	decodeJoints(pkt, realtimeOffsetActualPos, &out.ActualPos)
	decodeJoints(pkt, realtimeOffsetActualVel, &out.ActualVel)
	decodeJoints(pkt, realtimeOffsetActualAcc, &out.ActualAcc)
	decodeJoints(pkt, realtimeOffsetCurrent, &out.Current)
	decodeJoints(pkt, realtimeOffsetTorque, &out.Torque)
	return nil
}

func decodeJoints(pkt []byte, off int, out *[realtimeJoints]float32) {
	for i := range out {
		out[i] = math.Float32frombits(binary.LittleEndian.Uint32(pkt[off+4*i:]))
	}
}

// realtimeStream reads the real-time port in the background and sends each
// sample on its channel. When the channel is full the sample is dropped and
// counted, so a slow consumer never holds up the reader or the controller.
type realtimeStream struct {
	ch        chan realtimeSample
	drops     atomic.Uint64
	conn      *reportConn
	closeOnce sync.Once
}

// newRealtimeStream streams from addr into a channel of size buf. A failed
// first dial is logged and retried in the background, so a controller without
// this port costs only a warning.
func newRealtimeStream(ctx context.Context, addr string, buf int, logger logging.Logger) *realtimeStream {
	s := &realtimeStream{ch: make(chan realtimeSample, buf)}
	s.conn = &reportConn{
		name:         "real-time report",
		addr:         addr,
		logger:       logger,
		minLen:       realtimeMinLength,
		maxLen:       realtimeMaxLength,
		onPacket:     s.handlePacket,
		staleAfter:   realtimeStaleAfter,
		retryInitial: reportRetryInitial,
		retryCeiling: reportRetryCeiling,
	}
	//nolint:errcheck // with mustConnect unset, start never returns an error
	_ = s.conn.start(ctx, false)
	return s
}

// samples returns the channel samples arrive on; close closes it.
func (s *realtimeStream) samples() <-chan realtimeSample { return s.ch }

// handlePacket must never block: close waits for the reader to exit before
// closing the channel, and a blocked send would stop the socket draining.
func (s *realtimeStream) handlePacket(pkt []byte) error {
	var smp realtimeSample
	if err := decodeRealtime(pkt, &smp); err != nil {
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
func (s *realtimeStream) Drops() uint64 {
	if s == nil {
		return 0
	}
	return s.drops.Load()
}

// close stops the reader, then closes the channel. Safe on a nil stream, more
// than once, and concurrently.
func (s *realtimeStream) close() {
	if s == nil {
		return
	}
	s.conn.close()
	s.closeOnce.Do(func() { close(s.ch) })
}

func realtimeReportAddr(host string) string {
	return net.JoinHostPort(host, strconv.Itoa(defaultRealtimeReportPort))
}
