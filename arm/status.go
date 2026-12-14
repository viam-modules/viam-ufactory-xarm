package arm

import (
	"context"
	"fmt"
)

// Reasons Status gives for the arm not accepting a move. The names are shared
// with Viam's other arm modules so callers can handle every arm the same way.
const (
	reasonDisconnected = "disconnected"
	reasonEStop        = "estop"
	reasonFault        = "fault"
)

// faultReason classifies a non-zero controller error code.
func faultReason(code byte) string {
	switch code {
	case errCodeEStopButton, errCodeEStopIO, errCodeEStopSwitch:
		return reasonEStop
	default:
		return reasonFault
	}
}

// blocker is what stops the arm accepting a move.
type blocker struct {
	reason string
	// code is the controller error behind the reason, or 0 if there is none.
	code    byte
	message string
}

// statusEntry is the blocker as Status lists it.
func (b *blocker) statusEntry() map[string]any {
	entry := map[string]any{"reason": b.reason, "message": b.message}
	if b.code != 0 {
		entry["code"] = int(b.code)
	}
	return entry
}

// findBlocker returns what stops an arm reporting r from accepting a move, or
// nil if nothing does. setupErr is why setupMotion last failed, or nil.
//
// Servos that are off, engaged brakes, a paused or stopped controller state, a
// warning and the wrong mode do not block a move by themselves: setupMotion
// puts them right before the next one, so they count only once it has tried
// and failed. A controller error counts until checkReadyState clears it, since
// only trying shows whether it will clear.
func findBlocker(r richReport, setupErr error) *blocker {
	if r.ErrorCode != 0 {
		return &blocker{reason: faultReason(r.ErrorCode), code: r.ErrorCode, message: controllerError(r.ErrorCode).Error()}
	}
	if setupErr != nil {
		return &blocker{
			reason:  reasonFault,
			message: fmt.Sprintf("the last attempt to ready the arm for motion failed: %v", setupErr),
		}
	}
	return nil
}

// currentBlocker returns what stops the arm accepting a move right now, or nil
// if nothing does. It reads only what the module already holds, so it never
// waits on the controller or clears an error.
func (x *xArm) currentBlocker() *blocker {
	r, _, err := x.richStream.snapshot()
	if err != nil {
		return &blocker{reason: reasonDisconnected, message: err.Error()}
	}
	if x.cmdConn.unreachable() {
		return &blocker{reason: reasonDisconnected, message: "the last command could not reach the controller"}
	}
	var setupErr error
	if f := x.setupFailure.Load(); f != nil {
		setupErr = *f
	}
	return findBlocker(r, setupErr)
}

// Status reports whether the arm will accept a move and, if not, why.
func (x *xArm) Status(_ context.Context) (map[string]any, error) {
	b := x.currentBlocker()
	// structpb, which serializes this map, accepts []any but not a typed slice.
	reasons := []any{}
	if b != nil {
		reasons = append(reasons, b.statusEntry())
	}
	return map[string]any{"ready": b == nil, "not_ready_reasons": reasons}, nil
}
