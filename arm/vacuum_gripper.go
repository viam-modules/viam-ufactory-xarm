package arm

import (
	"context"
	"fmt"
	"sync/atomic"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/utils"
)

// ModelNameVacuumGripper is the ufactory vacuum gripper commonly attached to xArm6/xArm7/xArm850.
const ModelNameVacuumGripper = "vacuum_gripper"

// ModelNameVacuumGripperLite is the ufactory vacuum gripper commonly attached to the lite6.
const ModelNameVacuumGripperLite = "vacuum_gripper_lite"

// VacuumGripperModel model for the ufactory vacuum gripper.
var VacuumGripperModel = family.WithModel(ModelNameVacuumGripper)

// VacuumGripperModelLite is the ufactory vacuum gripper commonly attached to the lite6.
var VacuumGripperModelLite = family.WithModel(ModelNameVacuumGripperLite)

// connectionType selects which TGPIO pin-set drives the vacuum gripper.
// Plug-in (v1) uses user pins 0/1; contact (v2) uses user pins 3/4.
type connectionType string

const (
	connectionPlugin  connectionType = "plugin"
	connectionContact connectionType = "contact"
)

// vacuumPins returns the [ON-pin, OFF-pin] TGPIO user-pin pair for a connection type.
func vacuumPins(ct connectionType) [2]int {
	if ct == connectionContact {
		return [2]int{3, 4}
	}
	return [2]int{0, 1}
}

// resolveGripperConnectionType picks the effective connection type from the
// configured override, falling back to the detected submodel. The Lite always
// uses the plug-in path.
func resolveGripperConnectionType(configured, detectedSubmodel string, model resource.Model, logger logging.Logger) connectionType {
	if model == VacuumGripperModelLite {
		if configured != "" {
			logger.Warnf("connection_type %q ignored for %s; Lite uses the plug-in path", configured, model.Name)
		}
		return connectionPlugin
	}
	switch configured {
	case string(connectionContact):
		return connectionContact
	case string(connectionPlugin):
		return connectionPlugin
	default:
		if detectedSubmodel == submodelV2 {
			logger.Info("vacuum gripper: auto-detected contact (v2) connection; set connection_type in config to override")
			return connectionContact
		}
		return connectionPlugin
	}
}

func init() {
	resource.RegisterComponent(
		gripper.API,
		VacuumGripperModel,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newVacuumGripper,
		})
	resource.RegisterComponent(
		gripper.API,
		VacuumGripperModelLite,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newVacuumGripper,
		})
}

func newVacuumGripper(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	newConf, err := resource.NativeConfig[*GripperConfig](config)
	if err != nil {
		return nil, err
	}

	mf, err := newGripperKinematics(config.Model.Name, newConf, logger, func() ([]spatialmath.Geometry, error) {
		return vacuumGripperGeometries(config.Model, newConf.VacuumLengthMM)
	})
	if err != nil {
		return nil, fmt.Errorf("%s kinematics: %w", config.Model.Name, err)
	}

	g := &myVacuumGripper{
		name:     config.ResourceName(),
		conf:     newConf,
		logger:   logger,
		model:    config.Model,
		mf:       mf,
		useURDFs: newConf.UseURDFs,
		opMgr:    operation.NewSingleOperationManager(),
	}

	g.arm, err = arm.FromProvider(deps, newConf.Arm)
	if err != nil {
		return nil, err
	}

	g.detected = probeGripper(ctx, g.arm, gripperKindVacuum, logger)

	g.connType = resolveGripperConnectionType(newConf.ConnectionType, g.detected.submodel, config.Model, logger)
	g.releasePayload = registerGripperPreset(g.arm, config.Model.Name, g.detected, logger)

	return g, nil
}

type myVacuumGripper struct {
	resource.AlwaysRebuild

	name     resource.Name
	conf     *GripperConfig
	model    resource.Model
	mf       referenceframe.Model
	useURDFs bool

	arm arm.Arm

	opMgr     *operation.SingleOperationManager
	moving    atomic.Int32
	commanded atomic.Int32

	detected       detectedGripper
	connType       connectionType
	releasePayload func()

	logger logging.Logger
}

func (g *myVacuumGripper) Grab(ctx context.Context, extra map[string]any) (bool, error) {
	g.moving.Add(1)
	defer g.moving.Add(-1)
	ctx, done := g.opMgr.New(ctx)
	defer done()
	return g.grab(ctx)
}

func (g *myVacuumGripper) grab(ctx context.Context) (bool, error) {
	if err := g.setSuction(ctx, true); err != nil {
		return false, err
	}

	// Vacuum takes time to build, so wait for the seal.
	timeout := defaultVacuumSealTimeout
	if g.conf.VacuumSealTimeoutMS > 0 {
		timeout = time.Duration(g.conf.VacuumSealTimeoutMS) * time.Millisecond
	}
	deadline := time.Now().Add(timeout)
	busCtx := context.WithoutCancel(ctx)
	for {
		status, err := g.IsHoldingSomething(busCtx, nil)
		if err != nil {
			return false, err
		}
		if status.IsHoldingSomething || time.Now().After(deadline) {
			return status.IsHoldingSomething, nil
		}
		if !utils.SelectContextOrWait(ctx, 20*time.Millisecond) {
			return false, ctx.Err()
		}
	}
}

const defaultVacuumSealTimeout = 100 * time.Millisecond

func (g *myVacuumGripper) Open(ctx context.Context, extra map[string]any) error {
	g.moving.Add(1)
	defer g.moving.Add(-1)
	ctx, done := g.opMgr.New(ctx)
	defer done()
	return g.setSuction(ctx, false)
}

func (g *myVacuumGripper) setSuction(ctx context.Context, on bool) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	key, state := openVacuumKey, commandedOpen
	if on {
		key, state = grabVacuumKey, commandedClosed
	}
	g.commanded.Store(commandedUnknown)
	// Uncancelled so a supersede mid-exchange cannot reset the arm connection.
	if _, err := g.arm.DoCommand(context.WithoutCancel(ctx), map[string]any{
		key:               true,
		connectionTypeKey: string(g.connType),
	}); err != nil {
		return err
	}
	g.commanded.Store(state)
	return nil
}

func (g *myVacuumGripper) IsHoldingSomething(
	ctx context.Context,
	extra map[string]any,
) (gripper.HoldingStatus, error) {
	res, err := g.arm.DoCommand(ctx, map[string]any{
		getVacuumGripperStateKey: true,
		connectionTypeKey:        string(g.connType),
	})
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	return gripper.HoldingStatus{IsHoldingSomething: res[vacuumGripperStateKey].(bool)}, nil
}

func (g *myVacuumGripper) Name() resource.Name {
	return g.name
}

func (g *myVacuumGripper) Close(ctx context.Context) error {
	if g.releasePayload != nil {
		g.releasePayload()
	}
	return g.Stop(ctx, nil)
}

func (g *myVacuumGripper) DoCommand(ctx context.Context, cmd map[string]any) (map[string]any, error) {
	return map[string]any{}, nil
}

func (g *myVacuumGripper) IsMoving(context.Context) (bool, error) {
	return g.moving.Load() > 0, nil
}

// SetPercentOpen drives the vacuum, which is binary (on or off): below 0.5 it
// does exactly what Grab does, including the seal wait, and from 0.5 up exactly
// what Open does.
func (g *myVacuumGripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]any) error {
	if err := validatePercentOpen(percentOpen); err != nil {
		return err
	}
	g.moving.Add(1)
	defer g.moving.Add(-1)
	ctx, done := g.opMgr.New(ctx)
	defer done()
	if percentOpen < 0.5 {
		_, err := g.grab(ctx)
		return err
	}
	return g.setSuction(ctx, false)
}

// PercentOpen returns the last commanded state, 0.0 for suction on and 1.0 for
// off, not a measurement. It is an error before the first command.
func (g *myVacuumGripper) PercentOpen(context.Context, map[string]any) (float64, error) {
	return commandedPercentOpen(g.commanded.Load())
}

// Properties reports that the vacuum gripper supports percent-open control.
func (g *myVacuumGripper) Properties(context.Context, map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

// Stop cancels any call in flight and leaves the vacuum as it is, so a held part is not dropped.
func (g *myVacuumGripper) Stop(ctx context.Context, _ map[string]any) error {
	_, done := g.opMgr.New(ctx)
	done()
	return nil
}

func (g *myVacuumGripper) Geometries(ctx context.Context, _ map[string]any) ([]spatialmath.Geometry, error) {
	if g.useURDFs {
		gif, err := g.mf.Geometries(make([]referenceframe.Input, len(g.mf.DoF())))
		if err != nil {
			return nil, err
		}
		geoms := gif.Geometries()

		// The vacuum suction tube length is configurable per deployment; reflect
		// it as an additional thin collision body extending past the model's TCP.
		if g.conf.VacuumLengthMM > 0 {
			tube, err := spatialmath.NewBox(
				spatialmath.NewPoseFromPoint(r3.Vector{X: 0, Y: 0, Z: g.conf.VacuumLengthMM / 2}),
				r3.Vector{X: 5, Y: 5, Z: g.conf.VacuumLengthMM},
				"vacuum-gripper-tube")
			if err != nil {
				return nil, err
			}
			geoms = append(geoms, tube)
		}

		return geoms, nil
	}
	return vacuumGripperGeometries(g.model, g.conf.VacuumLengthMM)
}

// Hand-authored case dimensions for the vacuum gripper family.
var (
	vacuumCaseBoxSize     = r3.Vector{X: 70, Y: 93, Z: 117}
	vacuumLiteCaseBoxSize = r3.Vector{X: 51, Y: 51, Z: 54}
)

// vacuumGripperGeometries returns hand-authored housing + suction-tube
// boxes for the vacuum gripper family. Used when use_urdfs is false.
func vacuumGripperGeometries(model resource.Model, vacuumLengthMM float64) ([]spatialmath.Geometry, error) {
	var caseSize r3.Vector
	switch model {
	case VacuumGripperModel:
		caseSize = vacuumCaseBoxSize
	case VacuumGripperModelLite:
		caseSize = vacuumLiteCaseBoxSize
	default:
		return nil, fmt.Errorf("unsupported model %s", model)
	}

	caseBox, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{X: 0, Y: 0, Z: caseSize.Z / 2}),
		caseSize, "vacuum-gripper-box")
	if err != nil {
		return nil, err
	}
	tube, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{X: 0, Y: 0, Z: caseSize.Z + vacuumLengthMM/2}),
		r3.Vector{X: 5, Y: 5, Z: max(5, vacuumLengthMM)},
		"vacuum-gripper-tube")
	if err != nil {
		return nil, err
	}
	return []spatialmath.Geometry{caseBox, tube}, nil
}

func (g *myVacuumGripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.mf, nil
}

func (g *myVacuumGripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return []referenceframe.Input{}, nil
}

func (g *myVacuumGripper) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	return nil
}

func (g *myVacuumGripper) Status(_ context.Context) (map[string]any, error) {
	return map[string]any{}, nil
}
