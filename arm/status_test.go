package arm

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"net"
	"os"
	"sync"
	"testing"
	"time"

	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/protoutils"
	"go.viam.com/test"
)

// fakeController is a command-port listener for an arm holding one error code.
// It answers GetError and ClearError and acknowledges everything else.
type fakeController struct {
	mu        sync.Mutex
	errCode   byte
	clearable bool
}

func (f *fakeController) serve(t *testing.T) string {
	t.Helper()
	var lc net.ListenConfig
	ln, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	t.Cleanup(func() { _ = ln.Close() })
	go func() {
		for {
			conn, err := ln.Accept()
			if err != nil {
				return
			}
			go f.handle(conn)
		}
	}()
	return ln.Addr().String()
}

func (f *fakeController) handle(conn net.Conn) {
	defer func() { _ = conn.Close() }()
	header := make([]byte, 7)
	for {
		if _, err := io.ReadFull(conn, header); err != nil {
			return
		}
		if _, err := io.CopyN(io.Discard, conn, int64(binary.BigEndian.Uint16(header[4:6]))-1); err != nil {
			return
		}
		params := f.reply(header[6])
		resp := append([]byte{}, header[:4]...)
		resp = binary.BigEndian.AppendUint16(resp, uint16(1+len(params)))
		resp = append(resp, header[6])
		resp = append(resp, params...)
		if _, err := conn.Write(resp); err != nil {
			return
		}
	}
}

func (f *fakeController) reply(reg byte) []byte {
	f.mu.Lock()
	defer f.mu.Unlock()
	if reg == regMap["ClearError"] && f.clearable {
		f.errCode = 0
	}
	var state byte
	if f.errCode != 0 {
		state = errorState
	}
	if reg == regMap["GetError"] {
		return []byte{state, f.errCode, 0}
	}
	return []byte{state}
}

func TestFindBlocker(t *testing.T) {
	ready := richReport{State: reportStateSleeping, EnableMask: 0x3F, BrakeMask: 0x3F}
	setupErr := errors.New("servos would not enable")
	const setupMessage = "the last attempt to ready the arm for motion failed: servos would not enable"

	for _, tc := range []struct {
		name     string
		r        richReport
		setupErr error
		want     *blocker
	}{
		{name: "idle and ready", r: ready},
		{
			name: "e-stop button",
			r:    richReport{ErrorCode: errCodeEStopButton},
			want: &blocker{reasonEStop, errCodeEStopButton, "xArm: Emergency Stop Button Pushed In (C1)"},
		},
		{
			name: "e-stop IO",
			r:    richReport{ErrorCode: errCodeEStopIO},
			want: &blocker{reasonEStop, errCodeEStopIO, "xArm: Emergency IO Triggered (C2)"},
		},
		{
			name: "e-stop three-state switch",
			r:    richReport{ErrorCode: errCodeEStopSwitch},
			want: &blocker{reasonEStop, errCodeEStopSwitch, "xArm: Emergency Stop 3-State Switch Pressed (C3)"},
		},
		{
			name: "collision nothing has cleared yet",
			r:    richReport{ErrorCode: errCodeCollision},
			want: &blocker{reasonFault, errCodeCollision, "xArm: Collision Caused Abnormal Current (C31)"},
		},
		{
			name: "servo fault",
			r:    richReport{ErrorCode: 0x0B},
			want: &blocker{reasonFault, 0x0B, "xArm: Servo motor 1 error (C11)"},
		},
		{
			name: "code missing from the error table",
			r:    richReport{ErrorCode: 0xFE},
			want: &blocker{reasonFault, 0xFE, "xArm: UNKNOWN ERROR (C254)"},
		},
		// What an e-stop leaves behind once its error is cleared; the next move re-enables the arm.
		{name: "servos off and stopped with no error", r: richReport{State: 5}},
		{name: "warning only", r: richReport{State: reportStateSleeping, WarnCode: 0x0B, EnableMask: 0x3F, BrakeMask: 0x3F}},
		{name: "manual mode", r: richReport{Mode: manualMode, State: reportStateSleeping, EnableMask: 0x3F, BrakeMask: 0x3F}},
		{
			name:     "setup failed",
			r:        richReport{State: 5},
			setupErr: setupErr,
			want:     &blocker{reason: reasonFault, message: setupMessage},
		},
		{
			name:     "a controller error explains a failed setup",
			r:        richReport{ErrorCode: errCodeEStopButton},
			setupErr: setupErr,
			want:     &blocker{reasonEStop, errCodeEStopButton, "xArm: Emergency Stop Button Pushed In (C1)"},
		},
	} {
		t.Run(tc.name, func(t *testing.T) {
			test.That(t, findBlocker(tc.r, tc.setupErr), test.ShouldResemble, tc.want)
		})
	}
}

func TestStatus(t *testing.T) {
	ctx := context.Background()
	ready := richReport{Mode: servoMotionMode, State: reportStateSleeping, EnableMask: 0x3F, BrakeMask: 0x3F}

	// status goes through the helper that serves GetStatus, so a value its
	// serializer rejects fails here rather than on a live machine.
	status := func(t *testing.T, x *xArm) map[string]any {
		t.Helper()
		resp, err := protoutils.GetStatusFromResourceServer(ctx, x, &commonpb.GetStatusRequest{})
		test.That(t, err, test.ShouldBeNil)
		return resp.GetResult().AsMap()
	}
	newArm := func(t *testing.T, reports ...richReport) *xArm {
		t.Helper()
		s := newStoredRichStream(t)
		for _, r := range reports {
			s.store(r)
		}
		return &xArm{logger: logging.NewTestLogger(t), richStream: s, dof: 6}
	}
	notReady := func(reason map[string]any) map[string]any {
		return map[string]any{"ready": false, "not_ready_reasons": []any{reason}}
	}

	t.Run("ready", func(t *testing.T) {
		test.That(t, status(t, newArm(t, ready)), test.ShouldResemble, map[string]any{
			"ready":             true,
			"not_ready_reasons": []any{},
		})
	})

	t.Run("e-stopped", func(t *testing.T) {
		got := status(t, newArm(t, richReport{State: 4, ErrorCode: errCodeEStopButton}))
		test.That(t, got, test.ShouldResemble, notReady(map[string]any{
			"reason": reasonEStop, "code": 1.0, "message": "xArm: Emergency Stop Button Pushed In (C1)",
		}))
	})

	t.Run("servos off with no error is ready", func(t *testing.T) {
		test.That(t, status(t, newArm(t, richReport{State: 5}))["ready"], test.ShouldBeTrue)
	})

	t.Run("a failed setup is a fault with no code", func(t *testing.T) {
		x := newArm(t, richReport{State: 5})
		err := errors.New("servos would not enable")
		x.setupFailure.Store(&err)
		test.That(t, status(t, x), test.ShouldResemble, notReady(map[string]any{
			"reason":  reasonFault,
			"message": "the last attempt to ready the arm for motion failed: servos would not enable",
		}))
	})

	t.Run("no report yet is disconnected", func(t *testing.T) {
		test.That(t, status(t, newArm(t)), test.ShouldResemble, notReady(map[string]any{
			"reason": reasonDisconnected, "message": errNoReport.Error(),
		}))
	})

	t.Run("no stream is disconnected", func(t *testing.T) {
		x := &xArm{logger: logging.NewTestLogger(t), dof: 6}
		test.That(t, status(t, x), test.ShouldResemble, notReady(map[string]any{
			"reason": reasonDisconnected, "message": errNoReport.Error(),
		}))
	})

	t.Run("stale report is disconnected, whatever it last showed", func(t *testing.T) {
		x := newArm(t, richReport{ErrorCode: errCodeEStopButton})
		x.richStream.mu.Lock()
		x.richStream.received = time.Now().Add(-time.Hour)
		x.richStream.mu.Unlock()
		got := status(t, x)
		test.That(t, got["ready"], test.ShouldBeFalse)
		reasons := got["not_ready_reasons"].([]any)
		test.That(t, len(reasons), test.ShouldEqual, 1)
		reason := reasons[0].(map[string]any)
		test.That(t, reason["reason"], test.ShouldEqual, reasonDisconnected)
		test.That(t, reason["message"], test.ShouldStartWith, "latest controller report is ")
	})

	t.Run("command connection down while reports arrive is disconnected", func(t *testing.T) {
		x := newArm(t, ready)
		x.cmdConn = newModbusConn("", x.logger, nil)
		x.cmdConn.failed.Store(true)
		test.That(t, status(t, x), test.ShouldResemble, notReady(map[string]any{
			"reason": reasonDisconnected, "message": "the last command could not reach the controller",
		}))
	})
}

func TestSetupMotionRecordsFailure(t *testing.T) {
	ctx := context.Background()
	// With no report stream confirmMode cannot check the mode and lets setup pass.
	newArm := func(t *testing.T, addr string) *xArm {
		t.Helper()
		logger := logging.NewTestLogger(t)
		x := &xArm{logger: logger, dof: 6}
		x.payloadChecked.Store(true)
		x.cmdConn = newModbusConn(addr, logger, nil)
		t.Cleanup(func() { _ = x.cmdConn.close() })
		return x
	}
	deadAddr := func(t *testing.T) string {
		t.Helper()
		var lc net.ListenConfig
		ln, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
		test.That(t, err, test.ShouldBeNil)
		test.That(t, ln.Close(), test.ShouldBeNil)
		return ln.Addr().String()
	}

	t.Run("a controller that refuses is remembered until setup succeeds", func(t *testing.T) {
		c := &fakeController{errCode: errCodeEStopButton}
		x := newArm(t, c.serve(t))
		test.That(t, x.setupMotion(ctx, servoMotionMode), test.ShouldNotBeNil)
		test.That(t, x.setupFailure.Load(), test.ShouldNotBeNil)
		test.That(t, x.cmdConn.unreachable(), test.ShouldBeFalse)

		c.mu.Lock()
		c.clearable = true
		c.mu.Unlock()
		test.That(t, x.setupMotion(ctx, servoMotionMode), test.ShouldBeNil)
		test.That(t, x.setupFailure.Load(), test.ShouldBeNil)
	})

	t.Run("a dropped connection is not a setup failure", func(t *testing.T) {
		x := newArm(t, deadAddr(t))
		test.That(t, x.setupMotion(ctx, servoMotionMode), test.ShouldNotBeNil)
		test.That(t, x.setupFailure.Load(), test.ShouldBeNil)
		test.That(t, x.cmdConn.unreachable(), test.ShouldBeTrue)
	})

	t.Run("a cancelled caller is neither", func(t *testing.T) {
		x := newArm(t, deadAddr(t))
		cancelled, cancel := context.WithCancel(ctx)
		cancel()
		test.That(t, x.setupMotion(cancelled, servoMotionMode), test.ShouldNotBeNil)
		test.That(t, x.setupFailure.Load(), test.ShouldBeNil)
		test.That(t, x.cmdConn.unreachable(), test.ShouldBeFalse)
	})

	t.Run("the connection counts as back after one good exchange", func(t *testing.T) {
		x := newArm(t, (&fakeController{}).serve(t))
		x.cmdConn.failed.Store(true)
		test.That(t, x.checkReadyState(ctx, false), test.ShouldBeNil)
		test.That(t, x.cmdConn.unreachable(), test.ShouldBeFalse)
	})
}

// TestStatusOnHardware prints what a real controller reports, and the reason
// derived from it, each time either changes. Use it to check how an e-stop, a
// collision or a pulled cable shows up. It runs only when XARM_HOST names a
// reachable controller:
//
//	XARM_HOST=192.168.1.10 go test ./arm -run TestStatusOnHardware -v
//
// Nothing here clears errors, so a code stays until something else does.
func TestStatusOnHardware(t *testing.T) {
	host := os.Getenv("XARM_HOST")
	if host == "" {
		t.Skip("set XARM_HOST to a controller's address to watch its status")
	}
	const window = time.Minute

	s, err := newRichStream(t.Context(), richAddr(host), logging.NewTestLogger(t))
	test.That(t, err, test.ShouldBeNil)
	defer s.close()

	var last string
	tick := time.NewTicker(richPollInterval)
	defer tick.Stop()
	for deadline := time.Now().Add(window); time.Now().Before(deadline); <-tick.C {
		var line string
		if r, _, err := s.snapshot(); err != nil {
			line = fmt.Sprintf("reason=%s (%v)", reasonDisconnected, err)
		} else {
			reason := "none"
			if b := findBlocker(r, nil); b != nil {
				reason = b.reason
			}
			line = fmt.Sprintf("reason=%s state=%d mode=%d error=%d warn=%d enabled=%07b brakes_released=%07b",
				reason, r.State, r.Mode, r.ErrorCode, r.WarnCode, r.EnableMask, r.BrakeMask)
		}
		if line != last {
			t.Log(line)
			last = line
		}
	}
}
