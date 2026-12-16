package arm

import (
	"context"
	"fmt"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

// ModelNameGripperLite is the gripper commonly attached to the lite6.
const ModelNameGripperLite = "gripper_lite"

// GripperModelLite model for the ufactory gripper-lite.
var GripperModelLite = family.WithModel(ModelNameGripperLite)

func init() {
	resource.RegisterComponent(
		gripper.API,
		GripperModelLite,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newGripperLite,
		})
}

type myGripperLite struct {
	resource.AlwaysRebuild

	name resource.Name
	mf   referenceframe.Model
	// useMesh is set when the model carries the shipped collision mesh rather than the boxes
	useMesh bool

	arm   arm.Arm
	opMgr *operation.SingleOperationManager

	detected       detectedGripper
	releasePayload func()

	logger logging.Logger
}

func newGripperLite(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	newConf, err := resource.NativeConfig[*GripperConfig](config)
	if err != nil {
		return nil, err
	}

	useMesh := wantsMesh(config, newConf.UseCollisionMeshes, logger)
	mf, err := newGripperKinematics(ModelNameGripperLite, useMesh, newConf.MeshDecimationRatio, liteGripperGeometries)
	if err != nil {
		return nil, fmt.Errorf("gripper_lite kinematics: %w", err)
	}

	g := &myGripperLite{
		name:    config.ResourceName(),
		mf:      mf,
		useMesh: useMesh,
		logger:  logger,
		opMgr:   operation.NewSingleOperationManager(),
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
	ctx, done := g.opMgr.New(ctx)
	defer done()
	if _, err := g.arm.DoCommand(ctx, map[string]any{
		gripperLiteActionKey: gripperLiteActionClose,
	}); err != nil {
		return false, err
	}
	return true, nil
}

func (g *myGripperLite) Open(ctx context.Context, extra map[string]any) error {
	ctx, done := g.opMgr.New(ctx)
	defer done()
	_, err := g.arm.DoCommand(ctx, map[string]any{
		gripperLiteActionKey: gripperLiteActionOpen,
	})
	return err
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
	return g.opMgr.OpRunning(), nil
}

// SetPercentOpen is unsupported on the binary Lite gripper: viam-server falls back to Grab below 0.5 and Open at 0.5 and above.
func (g *myGripperLite) SetPercentOpen(context.Context, float64, map[string]any) error {
	return rdkgrpc.UnimplementedError
}

// PercentOpen is unsupported: the Lite gripper reports no jaw position.
func (g *myGripperLite) PercentOpen(context.Context, map[string]any) (float64, error) {
	return 0, rdkgrpc.UnimplementedError
}

// Properties reports that the Lite gripper does not support percent-open control.
func (g *myGripperLite) Properties(context.Context, map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: false}, nil
}

// Stop cancels any call in flight and drives both gripper outputs low.
func (g *myGripperLite) Stop(ctx context.Context, extra map[string]any) error {
	g.opMgr.CancelRunning(ctx)
	_, err := g.arm.DoCommand(ctx, map[string]any{
		gripperLiteActionKey: gripperLiteActionStop,
	})
	return err
}

func (g *myGripperLite) Geometries(ctx context.Context, _ map[string]any) ([]spatialmath.Geometry, error) {
	if g.useMesh {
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
