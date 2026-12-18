package arm

import "context"

// Reasons Status gives for the arm not accepting a move.
const (
	reasonDisconnected   = "disconnected"
	reasonEStop          = "estop"
	reasonProtectiveStop = "protective_stop"
	reasonFault          = "fault"
	reasonManualMode     = "manual_mode"
)

// faultReason classifies a non-zero controller error code.
func faultReason(code byte) string {
	switch code {
	case errCodeEStopButton, errCodeEStopIO, errCodeEStopSwitch:
		return reasonEStop
	case errCodeSelfCollision, errCodeCollision, errCodeSafetyBoundary:
		return reasonProtectiveStop
	default:
		return reasonFault
	}
}

// blocker is what stops the arm accepting a move.
type blocker struct {
	reason string
	// code is the controller error, or 0 if none.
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

// currentBlocker returns what stops the arm accepting a move, or nil. It reads
// only the cached report, so it never waits on the controller.
//
// Servos off, brakes, controller state, warnings and any mode but manual are
// not blockers: setupMotion fixes them before the next move. Manual mode is,
// because moves are rejected until something exits it.
func (x *xArm) currentBlocker() *blocker {
	r, _, err := x.richStream.snapshot()
	if err != nil {
		return &blocker{reason: reasonDisconnected, message: err.Error()}
	}
	if r.ErrorCode != 0 {
		return &blocker{reason: faultReason(r.ErrorCode), code: r.ErrorCode, message: controllerError(r.ErrorCode).Error()}
	}
	if r.Mode == manualMode {
		return &blocker{reason: reasonManualMode, message: errManualMode.Error()}
	}
	return nil
}

// Status reports whether the arm will accept a move and, if not, why.
func (x *xArm) Status(_ context.Context) (map[string]any, error) {
	b := x.currentBlocker()
	// structpb rejects typed slices.
	reasons := []any{}
	if b != nil {
		reasons = append(reasons, b.statusEntry())
	}
	return map[string]any{"ready": b == nil, "not_ready_reasons": reasons}, nil
}
