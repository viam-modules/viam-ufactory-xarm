package arm

import (
	"context"
	"fmt"
	"os"
	"testing"
	"time"

	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/protoutils"
	"go.viam.com/test"
)

func TestStatus(t *testing.T) {
	ctx := context.Background()
	ready := richReport{Mode: servoMotionMode, State: reportStateSleeping, EnableMask: 0x3F, BrakeMask: 0x3F}

	// Goes through the GetStatus serializer, so a value it rejects fails here.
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
	isReady := map[string]any{"ready": true, "not_ready_reasons": []any{}}

	for _, tc := range []struct {
		name string
		r    richReport
		want map[string]any
	}{
		{name: "idle and ready", r: ready, want: isReady},
		{
			name: "e-stop button",
			r:    richReport{State: 4, ErrorCode: errCodeEStopButton},
			want: notReady(map[string]any{
				"reason": reasonEStop, "code": 1.0, "message": "xArm: Emergency Stop Button Pushed In (C1)",
			}),
		},
		{
			name: "e-stop IO",
			r:    richReport{ErrorCode: errCodeEStopIO},
			want: notReady(map[string]any{"reason": reasonEStop, "code": 2.0, "message": "xArm: Emergency IO Triggered (C2)"}),
		},
		{
			name: "e-stop three-state switch",
			r:    richReport{ErrorCode: errCodeEStopSwitch},
			want: notReady(map[string]any{
				"reason": reasonEStop, "code": 3.0, "message": "xArm: Emergency Stop 3-State Switch Pressed (C3)",
			}),
		},
		{
			name: "collision nothing has cleared yet",
			r:    richReport{ErrorCode: errCodeCollision},
			want: notReady(map[string]any{
				"reason": reasonProtectiveStop, "code": 31.0, "message": "xArm: Collision Caused Abnormal Current (C31)",
			}),
		},
		{
			name: "self collision",
			r:    richReport{ErrorCode: errCodeSelfCollision},
			want: notReady(map[string]any{
				"reason": reasonProtectiveStop, "code": 22.0, "message": "xArm: Self Collision Error (C22)",
			}),
		},
		{
			name: "safety boundary",
			r:    richReport{ErrorCode: errCodeSafetyBoundary},
			want: notReady(map[string]any{
				"reason": reasonProtectiveStop, "code": 35.0, "message": "xArm: Safety Boundary Limit (C35)",
			}),
		},
		{
			name: "servo fault",
			r:    richReport{ErrorCode: 0x0B},
			want: notReady(map[string]any{"reason": reasonFault, "code": 11.0, "message": "xArm: Servo motor 1 error (C11)"}),
		},
		{
			name: "code missing from the error table",
			r:    richReport{ErrorCode: 0xFE},
			want: notReady(map[string]any{"reason": reasonFault, "code": 254.0, "message": "xArm: UNKNOWN ERROR (C254)"}),
		},
		// What a cleared e-stop leaves behind.
		{name: "servos off and stopped with no error", r: richReport{State: 5}, want: isReady},
		{
			name: "warning only",
			r:    richReport{State: reportStateSleeping, WarnCode: 0x0B, EnableMask: 0x3F, BrakeMask: 0x3F},
			want: isReady,
		},
		{
			name: "manual mode",
			r:    richReport{Mode: manualMode, State: reportStateSleeping, EnableMask: 0x3F, BrakeMask: 0x3F},
			want: notReady(map[string]any{"reason": reasonManualMode, "message": errManualMode.Error()}),
		},
		{
			name: "controller error in manual mode",
			r:    richReport{Mode: manualMode, State: 4, ErrorCode: 0x25},
			want: notReady(map[string]any{
				"reason": reasonFault, "code": 37.0, "message": "xArm: Abnormal Motion in Manual Mode (C37)",
			}),
		},
	} {
		t.Run(tc.name, func(t *testing.T) {
			test.That(t, status(t, newArm(t, tc.r)), test.ShouldResemble, tc.want)
		})
	}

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
}

// TestStatusOnHardware logs a real controller's report and the derived reason
// on each change. It never clears errors. Run with:
//
//	XARM_HOST=192.168.1.10 go test ./arm -run TestStatusOnHardware -v
func TestStatusOnHardware(t *testing.T) {
	host := os.Getenv("XARM_HOST")
	if host == "" {
		t.Skip("set XARM_HOST to a controller's address to watch its status")
	}
	const window = time.Minute

	logger := logging.NewTestLogger(t)
	s, err := newRichStream(t.Context(), richAddr(host), logger)
	test.That(t, err, test.ShouldBeNil)
	defer s.close()
	x := &xArm{logger: logger, richStream: s}

	var last string
	tick := time.NewTicker(richPollInterval)
	defer tick.Stop()
	for deadline := time.Now().Add(window); time.Now().Before(deadline); <-tick.C {
		line := "reason=none"
		if b := x.currentBlocker(); b != nil {
			line = "reason=" + b.reason
		}
		if r, _, err := s.snapshot(); err == nil {
			line += fmt.Sprintf(" state=%d mode=%d error=%d warn=%d enabled=%07b brakes_released=%07b",
				r.State, r.Mode, r.ErrorCode, r.WarnCode, r.EnableMask, r.BrakeMask)
		}
		if line != last {
			t.Log(line)
			last = line
		}
	}
}
