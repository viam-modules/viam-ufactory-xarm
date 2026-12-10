package arm

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
	rutils "go.viam.com/rdk/utils"
	"go.viam.com/utils"
)

const (
	// ModelNameGripper is the gripper commonly attached to xArm6/xArm7.
	ModelNameGripper = "gripper"
	// ModelNameGripperLite is the gripper commonly attached to the lite6.
	ModelNameGripperLite = "gripper_lite"
)

var (
	// GripperModel model for the ufactory gripper.
	GripperModel = family.WithModel(ModelNameGripper)
	// GripperModelLite model for the ufactory gripper-lite.
	GripperModelLite = family.WithModel(ModelNameGripperLite)
)

// Raw Fn700/Fn702 pulse thresholds. The register scale (0..850 over the full
// stroke) is the same on G1 and G2 — only the millimetre mapping differs, and we
// never expose millimetres — so these serve both. On G2 they are a fallback:
// holding is read from the status register instead.
const fullyClosedThreshold = 10
const fullyOpenThreshold = 830
const fullyOpenPosition = 840

// gripperGoalTolerance is how close (in raw position units) the jaws must be to
// a moveG2 goal to count the move as already done. The G2 settles a few units
// off its target — an Open to 840 rests around 837-841 — so this is a little
// wider than goToPosition's ±6.
const gripperGoalTolerance = 10

// G2 defaults. Speed is in raw Fn303/FnC01 pulses: UFactory's documented G2
// default is 2000 (G1's is 1500, which we leave to the gripper's own firmware
// rather than writing it). Force is the 1-100 percentage the SDKs default to in
// set_gripper_g2_position.
const (
	defaultGripperSpeedG2 = 2000
	defaultGripperForceG2 = 50
)

// gripperStatusTimeout bounds the G2 move poll, matching the SDKs' 10s default.
const gripperStatusTimeout = 10 * time.Second

// GripperConfig config for gripper.
type GripperConfig struct {
	Arm            string
	VacuumLengthMM float64 `json:"vacuum_length_mm"`
	GripperSpeed   int     `json:"gripper_speed,omitempty"`
	// GripperVersion pins the standard gripper's hardware generation to "g1" or
	// "g2", bypassing detection completely. Empty (the default) detects it by
	// probing for force-control support.
	GripperVersion string `json:"gripper_version,omitempty"`
	// GripperForce is the G2 grasp force as a percentage, 1-100. Ignored on G1,
	// which has no force register. 0 means defaultGripperForceG2.
	GripperForce int `json:"gripper_force,omitempty"`
	// ConnectionType overrides vacuum wiring detection: "plugin" or "contact".
	// Empty means auto-detect from the arm model.
	ConnectionType string `json:"connection_type,omitempty"`
	// VacuumSealTimeoutMS is how long Grab waits for the vacuum seal sensor
	// before reporting a miss. 0 means defaultVacuumSealTimeout.
	VacuumSealTimeoutMS int `json:"vacuum_seal_timeout_ms,omitempty"`
	// UseURDFs opts into URDF-derived mesh geometries. When false (the
	// default) the gripper reports the hand-authored bounding boxes that
	// shipped before mesh support landed.
	UseURDFs bool `json:"use_urdfs,omitempty"`
	// MeshDecimationRatio only applies when UseURDFs is true. Each gripper
	// URDF has exactly one mesh, so a scalar is enough. Pointer so a
	// missing field (nil) is distinguishable from an explicit value; the
	// call site substitutes an internal default when nil. Must be in (0, 1]
	// when set — 0 is a validation error (not a "use the default" sentinel).
	MeshDecimationRatio *float64 `json:"mesh_decimation_ratio,omitempty"`
}

// Validate validates the config.
func (cfg *GripperConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Arm == "" {
		return nil, nil, utils.NewConfigValidationFieldRequiredError(path, "arm")
	}
	if cfg.GripperSpeed != 0 && (cfg.GripperSpeed < 1 || cfg.GripperSpeed > 5000) {
		return nil, nil, fmt.Errorf("gripper_speed must be between 1 and 5000, got %d", cfg.GripperSpeed)
	}
	switch cfg.GripperVersion {
	case "", submodelG1, submodelG2:
	default:
		return nil, nil, fmt.Errorf(`gripper_version must be %q or %q, got %q`, submodelG1, submodelG2, cfg.GripperVersion)
	}
	if cfg.GripperForce != 0 && (cfg.GripperForce < 1 || cfg.GripperForce > 100) {
		return nil, nil, fmt.Errorf("gripper_force must be between 1 and 100, got %d", cfg.GripperForce)
	}
	switch cfg.ConnectionType {
	case "", string(connectionPlugin), string(connectionContact):
	default:
		return nil, nil, fmt.Errorf(`connection_type must be "plugin" or "contact", got %q`, cfg.ConnectionType)
	}
	if cfg.VacuumSealTimeoutMS < 0 {
		return nil, nil, fmt.Errorf("vacuum_seal_timeout_ms must be non-negative, got %d", cfg.VacuumSealTimeoutMS)
	}
	if cfg.MeshDecimationRatio != nil {
		r := *cfg.MeshDecimationRatio
		if r <= 0 || r > 1 {
			return nil, nil, fmt.Errorf("mesh_decimation_ratio must be in (0, 1] when set, got %f", r)
		}
	}
	return []string{cfg.Arm}, nil, nil
}

func init() {
	resource.RegisterComponent(
		gripper.API,
		GripperModel,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newGripper,
		})
	resource.RegisterComponent(
		gripper.API,
		GripperModelLite,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newGripperLite,
		})
}

type myGripperLite struct {
	resource.AlwaysRebuild

	name     resource.Name
	mf       referenceframe.Model
	useURDFs bool

	arm       arm.Arm
	motion    latestWins
	commanded atomic.Int32

	detected       detectedGripper
	releasePayload func()

	logger logging.Logger
}

// latestWins serializes a gripper's commands so each new one cancels every older
// one, including those still waiting to start, and an older one can never cancel a newer one.
type latestWins struct {
	mu  sync.Mutex
	seq atomic.Uint64
	cur *pendingCmd
	// A counter, not a bool, so a superseding move leaves no false gap in IsMoving.
	moving atomic.Int32
}

type pendingCmd struct {
	cancel context.CancelFunc
	done   chan struct{}
}

// register makes a command current and returns the previous one, or nil if a
// newer command arrived after seq was taken.
func (l *latestWins) register(ctx context.Context, seq uint64) (context.Context, *pendingCmd, *pendingCmd) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.seq.Load() != seq {
		return nil, nil, nil
	}
	ctx, cancel := context.WithCancel(ctx)
	op := &pendingCmd{cancel: cancel, done: make(chan struct{})}
	prev := l.cur
	l.cur = op
	return ctx, op, prev
}

func (l *latestWins) release(op *pendingCmd) {
	op.cancel()
	l.mu.Lock()
	if l.cur == op {
		l.cur = nil
	}
	l.mu.Unlock()
	close(op.done)
}

// begin makes a motion call the current command, cancelling and waiting out the
// previous one. A call already superseded returns context.Canceled untouched.
// IsMoving reports the call until end is called.
func (l *latestWins) begin(ctx context.Context) (context.Context, func(), error) {
	l.moving.Add(1)
	ctx, op, prev := l.register(ctx, l.seq.Add(1))
	if op == nil {
		l.moving.Add(-1)
		return nil, nil, context.Canceled
	}
	end := func() {
		l.release(op)
		l.moving.Add(-1)
	}
	if prev != nil {
		prev.cancel()
		select {
		case <-prev.done:
		case <-ctx.Done():
			// prev may not have written its target yet, so hold the slot until it exits.
			go func() {
				<-prev.done
				end()
			}()
			return nil, nil, ctx.Err()
		}
	}
	return ctx, end, nil
}

// stop supersedes every motion call and waits for the current one to exit, even
// if ctx ends, so Stop's own command lands after the cancelled move's last write.
// The returned context is cancelled only if a newer command supersedes Stop.
func (l *latestWins) stop(ctx context.Context) (context.Context, func()) {
	ctx, op, prev := l.register(context.WithoutCancel(ctx), l.seq.Add(1))
	if prev != nil {
		prev.cancel()
		<-prev.done
	}
	return ctx, func() { l.release(op) }
}

// Last state a binary (open/closed) gripper was commanded to.
const (
	commandedUnknown int32 = iota
	commandedClosed
	commandedOpen
)

func validatePercentOpen(percentOpen float64) error {
	if math.IsNaN(percentOpen) || percentOpen < 0 || percentOpen > 1 {
		return fmt.Errorf("percent_open must be between 0.0 and 1.0, got %v", percentOpen)
	}
	return nil
}

func commandedPercentOpen(state int32) (float64, error) {
	switch state {
	case commandedClosed:
		return 0, nil
	case commandedOpen:
		return 1, nil
	default:
		return 0, errors.New("percent open is unknown until the gripper is next commanded open or closed")
	}
}

func newGripperLite(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	newConf, err := resource.NativeConfig[*GripperConfig](config)
	if err != nil {
		return nil, err
	}

	mf, err := newGripperKinematics(ModelNameGripperLite, newConf, logger, liteGripperGeometries)
	if err != nil {
		return nil, fmt.Errorf("gripper_lite kinematics: %w", err)
	}

	g := &myGripperLite{
		name:     config.ResourceName(),
		mf:       mf,
		useURDFs: newConf.UseURDFs,
		logger:   logger,
	}

	g.arm, err = arm.FromProvider(deps, newConf.Arm)
	if err != nil {
		return nil, err
	}

	g.detected = probeGripper(ctx, g.arm, gripperKindBio, logger)
	g.releasePayload = registerGripperPreset(g.arm, ModelNameGripperLite, g.detected, logger)

	return g, nil
}

func (g *myGripperLite) Grab(ctx context.Context, extra map[string]any) (bool, error) {
	if err := g.move(ctx, gripperLiteActionClose); err != nil {
		return false, err
	}
	return true, nil
}

func (g *myGripperLite) Open(ctx context.Context, extra map[string]any) error {
	return g.move(ctx, gripperLiteActionOpen)
}

// move sends a Lite gripper action, superseding any call in flight.
func (g *myGripperLite) move(ctx context.Context, action string) error {
	ctx, end, err := g.motion.begin(ctx)
	if err != nil {
		return err
	}
	defer end()
	return g.sendAction(ctx, action)
}

func (g *myGripperLite) sendAction(ctx context.Context, action string) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	g.commanded.Store(commandedUnknown)
	// Uncancelled so a supersede mid-exchange cannot reset the arm connection.
	if _, err := g.arm.DoCommand(context.WithoutCancel(ctx), map[string]any{
		gripperLiteActionKey: action,
	}); err != nil {
		return err
	}
	switch action {
	case gripperLiteActionClose:
		g.commanded.Store(commandedClosed)
	case gripperLiteActionOpen:
		g.commanded.Store(commandedOpen)
	}
	return nil
}

// IsHoldingSomething reads DIGITAL_OUT (0x0A15) via TGPIO_R16B — see the
// gripperLiteActionIsClosed case in liteGripperAction.
func (g *myGripperLite) IsHoldingSomething(
	ctx context.Context,
	extra map[string]any,
) (gripper.HoldingStatus, error) {
	res, err := g.arm.DoCommand(ctx, map[string]any{
		gripperLiteActionKey: gripperLiteActionIsClosed,
	})
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	val, ok := res[gripperLiteActionKey]
	if !ok {
		return gripper.HoldingStatus{}, fmt.Errorf("command %s didn't return key %s instead got %+v", gripperLiteActionIsClosed, gripperLiteActionKey, res)
	}
	converted, ok := val.(map[string]any)
	if !ok {
		return gripper.HoldingStatus{}, fmt.Errorf("expected map[string]interface{} got %v of type %T", val, val)
	}
	isHoldingRaw, ok := converted[gripperLiteActionIsClosed]
	if !ok {
		return gripper.HoldingStatus{}, fmt.Errorf("response doesn't contain the key: %s have : %v", gripperLiteActionIsClosed, val)
	}
	isHolding, ok := isHoldingRaw.(bool)
	if !ok {
		return gripper.HoldingStatus{}, fmt.Errorf("key `%s` value is not a bool, %v is a %T", gripperLiteActionIsClosed, isHoldingRaw, isHoldingRaw)
	}
	return gripper.HoldingStatus{IsHoldingSomething: isHolding}, nil
}

func (g *myGripperLite) Name() resource.Name {
	return g.name
}

func (g *myGripperLite) Close(ctx context.Context) error {
	if g.releasePayload != nil {
		g.releasePayload()
	}
	return g.Stop(ctx, nil)
}

func (g *myGripperLite) DoCommand(ctx context.Context, cmd map[string]any) (map[string]any, error) {
	return map[string]any{}, nil
}

func (g *myGripperLite) IsMoving(context.Context) (bool, error) {
	return g.motion.moving.Load() > 0, nil
}

// SetPercentOpen drives the Lite gripper, which is binary: below 0.5 it does
// exactly what Grab does and from 0.5 up exactly what Open does.
func (g *myGripperLite) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]any) error {
	if err := validatePercentOpen(percentOpen); err != nil {
		return err
	}
	if percentOpen < 0.5 {
		return g.move(ctx, gripperLiteActionClose)
	}
	return g.move(ctx, gripperLiteActionOpen)
}

// PercentOpen returns the last commanded state, 0.0 for closed and 1.0 for open,
// not a measurement: the Lite gripper reports no jaw position. It is an error
// before the first command and after Stop, when the jaws may be anywhere.
func (g *myGripperLite) PercentOpen(context.Context, map[string]any) (float64, error) {
	return commandedPercentOpen(g.commanded.Load())
}

// Properties reports that the Lite gripper supports percent-open control.
func (g *myGripperLite) Properties(context.Context, map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

// Stop cancels any call in flight and drives both gripper outputs low.
func (g *myGripperLite) Stop(ctx context.Context, extra map[string]any) error {
	ctx, release := g.motion.stop(ctx)
	defer release()
	return g.sendAction(ctx, gripperLiteActionStop)
}

func (g *myGripperLite) Geometries(ctx context.Context, _ map[string]any) ([]spatialmath.Geometry, error) {
	if g.useURDFs {
		gif, err := g.mf.Geometries(make([]referenceframe.Input, len(g.mf.DoF())))
		if err != nil {
			return nil, err
		}
		return gif.Geometries(), nil
	}
	return liteGripperGeometries()
}

func (g *myGripperLite) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.mf, nil
}

func (g *myGripperLite) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return []referenceframe.Input{}, nil
}

func (g *myGripperLite) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	return nil
}

func (g *myGripperLite) Status(_ context.Context) (map[string]any, error) {
	return map[string]any{}, nil
}

type myGripper struct {
	resource.AlwaysRebuild

	name     resource.Name
	mf       referenceframe.Model
	useURDFs bool

	arm arm.Arm

	motion              latestWins
	unsettled           atomic.Bool
	positionModeReady   atomic.Bool
	warnPositionCmdOnce sync.Once

	detected       detectedGripper
	releasePayload func()
	// speed and force are the resolved G2 FnCxx parameters. Unused on G1.
	speed, force uint16

	logger logging.Logger
}

func newGripper(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	newConf, err := resource.NativeConfig[*GripperConfig](config)
	if err != nil {
		return nil, err
	}

	a, err := arm.FromProvider(deps, newConf.Arm)
	if err != nil {
		return nil, err
	}

	x, err := rutils.AssertType[*xArm](a)
	if err != nil {
		return nil, fmt.Errorf("standard gripper: %w", err)
	}

	// A pinned gripper_version is taken at face value; otherwise probe. Either way
	// this has to settle before the kinematics model is built, because G1 and G2
	// report different collision geometry.
	detected := detectedGripper{kind: gripperKindStandard, submodel: newConf.GripperVersion}
	if newConf.GripperVersion != "" {
		logger.Infof("standard gripper: configured as %s, skipping detection", newConf.GripperVersion)
	} else if detected, err = resolveGripperSubmodel(ctx, x, logger); err != nil {
		return nil, err
	}
	submodel := detected.submodel

	if newConf.UseURDFs && submodel == submodelG2 {
		logger.Warn("gripper: use_urdfs is set but only the G1 mesh ships, so this G2 will report G1 collision geometry; " +
			"unset use_urdfs to get the G2 bounding boxes")
	}
	mf, err := newGripperKinematics(ModelNameGripper, newConf, logger, func() ([]spatialmath.Geometry, error) {
		return standardGripperGeometries(submodel)
	})
	if err != nil {
		return nil, fmt.Errorf("gripper kinematics: %w", err)
	}

	g := &myGripper{
		name:     config.ResourceName(),
		mf:       mf,
		useURDFs: newConf.UseURDFs,
		arm:      a,
		detected: detected,
		force:    defaultGripperForceG2,
		logger:   logger,
	}
	if newConf.GripperForce != 0 {
		g.force = uint16(newConf.GripperForce) //nolint:gosec // Validate bounds it to 1-100.
	}

	// G1 keeps its historical behaviour: only write Fn303 when the user asked for a
	// speed, otherwise leave the gripper on its own 1500 default. The G2 runs it
	// unconditionally for the setupGripper side effect — the gripper has to be
	// enabled before the first force-control write, and nothing else does that. The
	// Fn303 write is also the speed a G2's position moves (SetPercentOpen) run at.
	g.speed = defaultGripperSpeedG2
	if newConf.GripperSpeed != 0 {
		g.speed = uint16(newConf.GripperSpeed) //nolint:gosec // GripperSpeed is validated to fit uint16
	}
	if newConf.GripperSpeed != 0 || submodel == submodelG2 {
		if err := x.setupGripper(ctx); err != nil {
			return nil, fmt.Errorf("failed to set up gripper: %w", err)
		}
		if err := x.setGripperSpeed(ctx, g.speed); err != nil {
			return nil, fmt.Errorf("failed to set gripper speed: %w", err)
		}
	}
	g.releasePayload = registerGripperPreset(x, ModelNameGripper, detected, logger)

	return g, nil
}

// bus resolves the arm to the concrete type that owns the gripper Modbus
// transport.
func (g *myGripper) bus() (*xArm, error) {
	return rutils.AssertType[*xArm](g.arm)
}

// submodel is submodelG1 or submodelG2 and selects the Open/Grab protocol: G1
// uses the plain Fn700 position move plus a position-stall poll, G2 the force
// block-write plus the status register. Proportional moves (moveTo) use the
// Fn700 move on both.
func (g *myGripper) submodel() string {
	return g.detected.submodel
}

// closedPosition is where Grab drives the jaws: 0 on a G2 (SDK clamp), 2 on a G1 (historical).
func (g *myGripper) closedPosition() int {
	if g.submodel() == submodelG2 {
		return 0
	}
	return 2
}

func (g *myGripper) Grab(ctx context.Context, extra map[string]any) (bool, error) {
	if g.submodel() == submodelG2 {
		status, err := g.moveG2(ctx, g.closedPosition())
		if err != nil {
			return false, err
		}
		return status&gripperStateMask == gripperStateDetected, nil
	}

	pos, err := g.goToPosition(ctx, g.closedPosition())
	if err != nil {
		return false, err
	}

	return pos > fullyClosedThreshold, nil
}

func (g *myGripper) Open(ctx context.Context, extra map[string]any) error {
	if g.submodel() == submodelG2 {
		_, err := g.moveG2(ctx, fullyOpenPosition)
		return err
	}

	_, err := g.goToPosition(ctx, fullyOpenPosition)
	return err
}

// SetPercentOpen maps 0.0 onto where Grab closes to and 1.0 onto where Open
// opens to, and moves there with a plain position move on both generations (see
// moveTo). It blocks until the move settles and is superseded by any later move or Stop.
func (g *myGripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]any) error {
	if err := validatePercentOpen(percentOpen); err != nil {
		return err
	}
	closed := g.closedPosition()
	return g.moveTo(ctx, closed+int(math.Round(percentOpen*float64(fullyOpenPosition-closed))))
}

// moveTo moves the jaws to a raw 0..850 position with a plain Fn700 position
// move on both generations, so a streamed caller can retarget mid-move. A G2's
// Open and Grab use the force block instead, but every force-block write restarts
// the grasp from a 0->1 enable transition, so a G2 retargeted that way at teleop
// rates (~20 Hz) barely moves until the stream pauses. The first position move
// after a force-block move clears the control mode and restores the speed once;
// see goToPositionOp.
func (g *myGripper) moveTo(ctx context.Context, goal int) error {
	_, err := g.goToPosition(ctx, goal)
	return err
}

// PercentOpen returns the measured jaw position on the SetPercentOpen scale,
// clamped to [0, 1].
func (g *myGripper) PercentOpen(ctx context.Context, extra map[string]any) (float64, error) {
	pos, err := g.getPosition(ctx)
	if err != nil {
		return 0, err
	}
	closed := g.closedPosition()
	return math.Max(0, math.Min(1, float64(pos-closed)/float64(fullyOpenPosition-closed))), nil
}

// Properties reports that the standard gripper supports percent-open control.
func (g *myGripper) Properties(context.Context, map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

// IsHoldingSomething reports the G2's own object-detected bit, which is
// authoritative the instant it is read. The G1 has no status register, so it
// keeps inferring holding from where the jaws came to rest.
func (g *myGripper) IsHoldingSomething(
	ctx context.Context,
	extra map[string]any,
) (gripper.HoldingStatus, error) {
	if g.submodel() == submodelG2 {
		status, err := g.getStatus(ctx)
		if err != nil {
			return gripper.HoldingStatus{}, err
		}
		meta := map[string]any{"status": status}
		// Position is best-effort here: it is useful telemetry but must not turn
		// a good holding answer into an error.
		if pos, err := g.getPosition(ctx); err == nil {
			meta["position"] = pos
		} else {
			g.logger.Debugf("gripper position read failed during IsHoldingSomething: %v", err)
		}
		return gripper.HoldingStatus{
			IsHoldingSomething: status&gripperStateMask == gripperStateDetected,
			Meta:               meta,
		}, nil
	}

	pos, err := g.getPosition(ctx)
	if err != nil {
		return gripper.HoldingStatus{}, err
	}

	isHoldingSomething := pos > fullyClosedThreshold && pos < fullyOpenThreshold

	return gripper.HoldingStatus{
		IsHoldingSomething: isHoldingSomething,
		Meta: map[string]any{
			"position": pos,
		},
	}, nil
}

// gripperForceControlRegs is the FnCxx block: enable, speed, force, position
// high, position low. Writing it applies force atomically with the move — the G1
// has no equivalent, which is also how the two are told apart.
const gripperForceControlRegs = 5

// writeForceControlBlock issues the G2 grasp write. Clearing FnC00 first makes the
// firmware see a 0->1 transition on the new write; without it, back-to-back
// grasps can be ignored while a hold is active.
//
// Package-level rather than a method so the arm's grab_with_torque DoCommand can
// share the one definition of this frame.
func writeForceControlBlock(ctx context.Context, x *xArm, speed, force uint16, position uint32) error {
	if err := x.disableGripperControlMode(ctx); err != nil {
		return err
	}
	return x.writeGripperRegisters(ctx, gripperControlModeReg, []uint16{
		1,
		speed,
		force,
		uint16(position >> 16),
		uint16(position & 0xFFFF),
	})
}

// moveG2 issues the force block-write and waits on the status register,
// returning the status that ended the move.
func (g *myGripper) moveG2(ctx context.Context, goal int) (uint16, error) {
	ctx, end, err := g.motion.begin(ctx)
	if err != nil {
		return 0, err
	}
	defer end()

	x, err := g.bus()
	if err != nil {
		return 0, err
	}
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	g.unsettled.Store(true)
	// Uncancelled so a supersede mid-exchange cannot reset the shared connection.
	if err := writeForceControlBlock(context.WithoutCancel(ctx), x, g.speed, g.force, uint32(goal)); err != nil { //nolint:gosec // goal is 0..850.
		return 0, err
	}

	status, err := g.waitForStatus(ctx, goal, gripperStatusTimeout)
	if err == nil {
		g.unsettled.Store(false)
	}
	return status, err
}

// atMoveG2Goal reports whether the jaws are already idle at goal, letting
// waitForStatus finish a move that never needs to start. It requires the stopped state
// specifically: a fault must still surface through the write path, and an
// object-detected hold keeps the full write+wait so a re-Grab's returned status
// stays authoritative rather than being decided from a stale read.
func atMoveG2Goal(status uint16, pos, goal int) bool {
	return status&gripperStateMask == gripperStateStop &&
		math.Abs(float64(pos-goal)) <= gripperGoalTolerance
}

// waitForStatus mirrors _check_gripper_status in both UFactory SDKs: a move is
// only complete once the controller has reported IS_MOTION and then settled back
// to IS_STOP or IS_DETECTED. Treating the first idle reading as "done" is what
// forced callers to sleep before IsHoldingSomething — immediately after the
// write the gripper has not begun moving, so its status and position still
// describe the previous pose. If motion never starts, the move is done as soon
// as the jaws read idle at the goal (see atMoveG2Goal); otherwise the SDKs give
// up after 20 polls and call it done, and we do the same.
func (g *myGripper) waitForStatus(ctx context.Context, goal int, timeout time.Duration) (uint16, error) {
	const pollInterval = 100 * time.Millisecond
	const notStartedPolls = 20

	started := false
	notStarted := 0
	deadline := time.Now().Add(timeout)
	var status uint16

	busCtx := context.WithoutCancel(ctx)
	for time.Now().Before(deadline) {
		if !utils.SelectContextOrWait(ctx, pollInterval) {
			return status, ctx.Err()
		}
		var err error
		if status, err = g.getStatus(busCtx); err != nil {
			return status, err
		}
		switch status & gripperStateMask {
		case gripperStateFault:
			return status, fmt.Errorf("gripper reported a fault (status 0x%04x)", status)
		case gripperStateMotion:
			started = true
		default: // gripperStateStop or gripperStateDetected
			if started {
				return status, nil
			}
			if pos, err := g.getPosition(busCtx); err == nil && atMoveG2Goal(status, pos, goal) {
				return status, nil
			}
			notStarted++
			if notStarted >= notStartedPolls {
				return status, nil
			}
		}
	}
	return status, fmt.Errorf("gripper move did not complete within %s (status 0x%04x)", timeout, status)
}

func (g *myGripper) getStatus(ctx context.Context) (uint16, error) {
	x, err := g.bus()
	if err != nil {
		return 0, err
	}
	r, err := x.readGripperRegisters(ctx, standardGripperStatusReg, 1)
	if err != nil {
		return 0, err
	}
	if r.exception != 0 {
		return 0, fmt.Errorf("gripper status read rejected with Modbus exception 0x%02X (%v)", r.exception, r.params)
	}
	w := r.words()
	if len(w) != 1 {
		return 0, fmt.Errorf("bad gripper status response %v", r.params)
	}
	return w[0], nil
}

// goToPosition issues a plain Fn700 position move and polls until the jaws reach goal or stall.
func (g *myGripper) goToPosition(ctx context.Context, goal int) (int, error) {
	ctx, end, err := g.motion.begin(ctx)
	if err != nil {
		return 0, err
	}
	defer end()

	pos, err := g.goToPositionOp(ctx, goal)
	if err == nil {
		g.unsettled.Store(false)
	} else if ctx.Err() == nil {
		g.positionModeReady.Store(false)
	}
	return pos, err
}

func (g *myGripper) goToPositionOp(ctx context.Context, goal int) (int, error) {
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	x, err := g.bus()
	if err != nil {
		return 0, err
	}
	busCtx := context.WithoutCancel(ctx)
	// Only the first move after a force-block write (G2 Open/Grab, grab_with_torque,
	// a reconnect) or a failed move pays for setup; setupGripper then clears FnC00
	// and re-applies the Fn303 speed the block reset. Streamed moves skip it.
	if !g.positionModeReady.Load() || x.gripperControlMode.Load() {
		if err := x.setupGripper(busCtx); err != nil {
			return 0, err
		}
		g.positionModeReady.Store(true)
	}
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	g.unsettled.Store(true)
	if err := x.setGripperPosition(busCtx, uint32(goal)); err != nil { //nolint:gosec // goal is 0..850.
		return 0, err
	}

	old := -1
	start := time.Now()

	msSinceStuck := -1
	pollInterval := 30

	for {
		if !utils.SelectContextOrWait(ctx, time.Duration(pollInterval)*time.Millisecond) {
			return 0, ctx.Err()
		}

		pos, err := g.getPosition(busCtx)
		if err != nil {
			return 0, err
		}

		if math.Abs(float64(pos-goal)) <= 6 {
			return pos, nil
		}

		// if the gripper has stopped moving, return
		// might be grabbing something
		if old >= 0 && math.Abs(float64(pos-old)) <= 1 {
			msSinceStuck += pollInterval
			if msSinceStuck > 1000 {
				return pos, nil
			}
		} else {
			msSinceStuck = 0
		}

		old = pos
		// up timeout for high resistance grabs that take longer
		if time.Since(start) > (10 * time.Second) {
			return pos, nil
		}
	}
}

func (g *myGripper) getPosition(ctx context.Context) (int, error) {
	x, err := g.bus()
	if err != nil {
		return 0, err
	}
	pos, err := x.getGripperPosition(ctx)
	return int(pos), err
}

func (g *myGripper) Name() resource.Name {
	return g.name
}

func (g *myGripper) Close(ctx context.Context) error {
	if g.releasePayload != nil {
		g.releasePayload()
	}
	return g.Stop(ctx, nil)
}

// positionCmdDeprecated returns the deprecation notice for key, logging it once per instance.
func (g *myGripper) positionCmdDeprecated(key string) string {
	msg := fmt.Sprintf("DoCommand %q is deprecated and will be removed in a future release; "+
		"use the gripper API's SetPercentOpen and GetPercentOpen instead", key)
	g.warnPositionCmdOnce.Do(func() { g.logger.Warn(msg) })
	return msg
}

// DoCommand handles the gripper's extra commands. The "get" and "set" commands
// are deprecated and will be removed in a future release; use SetPercentOpen and
// PercentOpen instead.
func (g *myGripper) DoCommand(ctx context.Context, cmd map[string]any) (map[string]any, error) {
	if cmd["get"] == true {
		deprecated := g.positionCmdDeprecated("get")
		pos, err := g.getPosition(ctx)
		if err != nil {
			return nil, err
		}
		return map[string]any{"pos": pos, "deprecated": deprecated}, nil
	}
	if posF, ok := cmd["set"].(float64); ok {
		deprecated := g.positionCmdDeprecated("set")
		if err := g.moveTo(ctx, int(posF)); err != nil {
			return nil, err
		}
		pos, err := g.getPosition(ctx)
		if err != nil {
			return nil, err
		}
		return map[string]interface{}{"position": pos, "deprecated": deprecated}, nil
	}
	if _, ok := cmd[setGripperSpeedKey]; ok {
		return g.arm.DoCommand(ctx, cmd)
	}
	if _, ok := cmd[getGripperSpeedKey]; ok {
		return g.arm.DoCommand(ctx, cmd)
	}
	if _, ok := cmd[grabWithTorqueKey]; ok {
		g.motion.moving.Add(1)
		defer g.motion.moving.Add(-1)
		return g.arm.DoCommand(ctx, cmd)
	}
	return map[string]any{}, nil
}

// IsMoving is true while a move is in flight and, on a G2, while the gripper's
// own status register reports motion.
func (g *myGripper) IsMoving(ctx context.Context) (bool, error) {
	if g.motion.moving.Load() > 0 {
		return true, nil
	}
	if g.submodel() != submodelG2 {
		return false, nil
	}
	status, err := g.getStatus(ctx)
	if err != nil {
		return false, err
	}
	return status&gripperStateMask == gripperStateMotion, nil
}

// Stop cancels any in-flight move and, unless the gripper is idle and settled,
// commands the current position as the target, since the protocol has no stop command.
func (g *myGripper) Stop(ctx context.Context, _ map[string]any) error {
	wasMoving, err := g.IsMoving(ctx)
	if err != nil {
		g.logger.Debugf("gripper status read failed during Stop: %v", err)
	}
	ctx, release := g.motion.stop(ctx)
	defer release()
	if !wasMoving && !g.unsettled.Load() {
		return nil
	}
	if err := g.holdPosition(ctx); err != nil {
		return err
	}
	g.unsettled.Store(false)
	return nil
}

// holdPosition retargets the jaws to where they are now, in the mode the stopped
// move left the gripper in: a G2 still in force-control mode (after Open, Grab or
// a reconnect) holds through the force block, so a stopped grasp keeps its force
// limit; anything else, including a G2 position move, holds with a plain Fn700
// write, so Stop doesn't switch a G2 into force mode and make the next
// SetPercentOpen pay for setup again.
func (g *myGripper) holdPosition(ctx context.Context) error {
	x, err := g.bus()
	if err != nil {
		return err
	}
	busCtx := context.WithoutCancel(ctx)
	pos, err := g.getPosition(busCtx)
	if err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	target := uint32(max(pos, 0)) //nolint:gosec // clamped non-negative.
	if g.submodel() == submodelG2 && x.gripperControlMode.Load() {
		return writeForceControlBlock(busCtx, x, g.speed, g.force, target)
	}
	if err := x.setupGripper(busCtx); err != nil {
		g.positionModeReady.Store(false)
		return err
	}
	return x.setGripperPosition(busCtx, target)
}

func (g *myGripper) Geometries(ctx context.Context, _ map[string]any) ([]spatialmath.Geometry, error) {
	if g.useURDFs {
		gif, err := g.mf.Geometries(make([]referenceframe.Input, len(g.mf.DoF())))
		if err != nil {
			return nil, err
		}
		return gif.Geometries(), nil
	}
	return standardGripperGeometries(g.submodel())
}

func (g *myGripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.mf, nil
}

func (g *myGripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return []referenceframe.Input{}, nil
}

func (g *myGripper) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	return nil
}

func (g *myGripper) Status(_ context.Context) (map[string]any, error) {
	return map[string]any{}, nil
}

func standardGripperGeometries(version string) ([]spatialmath.Geometry, error) {
	caseBoxSize := r3.Vector{X: 50, Y: 100, Z: 100}
	clawSize := r3.Vector{X: 40, Y: 170, Z: 105}
	if version == submodelG2 {
		caseBoxSize = r3.Vector{X: 75, Y: 110, Z: 110}
		clawSize = r3.Vector{X: 45, Y: 120, Z: 112}
	}

	caseBox, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{X: 0, Y: 0, Z: caseBoxSize.Z / -2}),
		caseBoxSize, "case-gripper")
	if err != nil {
		return nil, err
	}
	claws, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{Z: 50 + (clawSize.Z / -2)}),
		clawSize, "claws")
	if err != nil {
		return nil, err
	}
	return []spatialmath.Geometry{caseBox, claws}, nil
}

// liteGripperGeometries — hand-authored boxes for the Lite gripper.
func liteGripperGeometries() ([]spatialmath.Geometry, error) {
	caseBoxSize := r3.Vector{X: 30, Y: 60, Z: 55.5}
	caseBox, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{X: 0, Y: 0, Z: caseBoxSize.Z / -2}),
		caseBoxSize, "case-gripper")
	if err != nil {
		return nil, err
	}
	clawSize := r3.Vector{X: 20, Y: 48, Z: 25}
	claws, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{Z: caseBoxSize.Z/2 + (clawSize.Z / -2)}),
		clawSize, "claws")
	if err != nil {
		return nil, err
	}
	return []spatialmath.Geometry{caseBox, claws}, nil
}
