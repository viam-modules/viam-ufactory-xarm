package arm

import (
	"context"
	"encoding/binary"
	"math"
	"path/filepath"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/utils"
	"go.viam.com/test"
)

func TestParseFTSensorData(t *testing.T) {
	// Build a controller frame: 1 leading byte, then 6 little-endian float32 values.
	want := []float64{-0.9871726, -2.9230627, -18.356257, -0.0012335, -0.0913722, 0.0069847}
	params := make([]byte, 1+6*4)
	for i, v := range want {
		binary.LittleEndian.PutUint32(params[i*4+1:i*4+5], math.Float32bits(float32(v)))
	}

	got, err := parseFTSensorData(params)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(got), test.ShouldEqual, 6)
	for i := range want {
		test.That(t, got[i], test.ShouldAlmostEqual, want[i], 1e-4)
	}

	_, err = parseFTSensorData(make([]byte, 4))
	test.That(t, err, test.ShouldNotBeNil)
}

func TestTrajectoryStreamValidator(t *testing.T) {
	// point builds a trajectory point at time `d` with `dof` zeroed joint positions.
	point := func(d time.Duration, dof int) arm.TrajectoryPoint {
		return arm.TrajectoryPoint{Time: d, Positions: make([]referenceframe.Input, dof)}
	}
	// pointWithVel is `point` plus a declared `Velocities` entry on each joint.
	pointWithVel := func(d time.Duration, dof int, vel float64) arm.TrajectoryPoint {
		p := point(d, dof)
		vels := make([]float64, dof)
		for i := range vels {
			vels[i] = vel
		}
		p.Constraints = &arm.KinematicConstraints{Velocities: vels}
		return p
	}
	// pointWithAcc is `point` plus a declared `Accelerations` entry on each joint.
	pointWithAcc := func(d time.Duration, dof int, acc float64) arm.TrajectoryPoint {
		p := point(d, dof)
		accs := make([]float64, dof)
		for i := range accs {
			accs[i] = acc
		}
		p.Constraints = &arm.KinematicConstraints{Accelerations: accs}
		return p
	}
	velLimits := []float64{1, 1, 1, 1, 1, 1}
	accLimits := []float64{2, 2, 2, 2, 2, 2}

	// The validator carries state across a stream, so each case feeds a whole sequence and asserts
	// where, if anywhere, the first rejection lands. A `failAtIdx` of -1 means the sequence is valid.
	for _, tc := range []struct {
		name      string
		points    []arm.TrajectoryPoint
		failAtIdx int
	}{
		{"valid increasing stream", []arm.TrajectoryPoint{point(0, 6), point(10*time.Millisecond, 6), point(20*time.Millisecond, 6)}, -1},
		{"first point must be t=0", []arm.TrajectoryPoint{point(5*time.Millisecond, 6)}, 0},
		{"time must strictly increase", []arm.TrajectoryPoint{point(0, 6), point(10*time.Millisecond, 6), point(10*time.Millisecond, 6)}, 2},
		{"time may not move backwards", []arm.TrajectoryPoint{point(0, 6), point(10*time.Millisecond, 6), point(5*time.Millisecond, 6)}, 2},
		{"dof must stay consistent", []arm.TrajectoryPoint{point(0, 6), point(10*time.Millisecond, 7)}, 1},
		{"positions must be non-empty", []arm.TrajectoryPoint{point(0, 0)}, 0},
		{"first point must be at rest", []arm.TrajectoryPoint{pointWithVel(0, 6, 0.5)}, 0},
		{"first point at rest with zero velocity is fine", []arm.TrajectoryPoint{pointWithVel(0, 6, 0), pointWithVel(10*time.Millisecond, 6, 0.5)}, -1},
		{"velocity over the limit", []arm.TrajectoryPoint{point(0, 6), pointWithVel(10*time.Millisecond, 6, 1.5)}, 1},
		{"acceleration over the limit", []arm.TrajectoryPoint{point(0, 6), pointWithAcc(10*time.Millisecond, 6, -2.5)}, 1},
	} {
		t.Run(tc.name, func(t *testing.T) {
			v := newTrajectoryStreamValidator()
			firstErrIdx := -1
			for i, pt := range tc.points {
				if err := v.validate(pt, velLimits, accLimits); err != nil {
					firstErrIdx = i
					break
				}
			}
			test.That(t, firstErrIdx, test.ShouldEqual, tc.failAtIdx)
		})
	}
}

func TestStreamLimits(t *testing.T) {
	logger := logging.NewTestLogger(t)
	t.Setenv("VIAM_MODULE_ROOT", filepath.Dir(armDir()))

	const speedDegs, accelDegs, tol = 45.0, 300.0, 1.01
	mo := moveOptions{speed: 0.5, acceleration: 2}

	for _, tc := range []struct {
		name               string
		useURDFs           bool
		wantVel, wantAccel float64
	}{
		{"json model uses its served limits", false, utils.DegToRad(speedDegs), utils.DegToRad(accelDegs)},
		// URDF models carry no rate limits, so the move's own speed and acceleration apply.
		{"urdf model falls back to the move options", true, mo.speed, mo.acceleration},
	} {
		t.Run(tc.name, func(t *testing.T) {
			m, err := MakeModelFrame("", ModelName6DOF, nil, nil, tc.useURDFs, nil, logger, 0, speedDegs, accelDegs)
			test.That(t, err, test.ShouldBeNil)

			vel, acc := streamLimits(m, mo, tol)
			test.That(t, vel, test.ShouldHaveLength, 6)
			test.That(t, acc, test.ShouldHaveLength, 6)
			for i := range vel {
				test.That(t, vel[i], test.ShouldAlmostEqual, tc.wantVel*tol, 1e-9)
				test.That(t, acc[i], test.ShouldAlmostEqual, tc.wantAccel*tol, 1e-9)
			}
		})
	}
}

func TestCheckJointConstraints(t *testing.T) {
	limits := []float64{1, 2, 3}

	for _, tc := range []struct {
		name    string
		values  []float64
		wantErr bool
	}{
		{"nil values are not checked", nil, false},
		{"within limits", []float64{0.5, 1.5, 2.5}, false},
		{"exactly at the limit", []float64{1, 2, 3}, false},
		{"over the limit on one joint", []float64{0.5, 2.1, 2.5}, true},
		{"negative values are checked by magnitude", []float64{0.5, -2.1, 2.5}, true},
		{"length must match the limits", []float64{0.5, 1.5}, true},
	} {
		t.Run(tc.name, func(t *testing.T) {
			err := checkJointConstraints("velocity", tc.values, limits)
			if tc.wantErr {
				test.That(t, err, test.ShouldNotBeNil)
			} else {
				test.That(t, err, test.ShouldBeNil)
			}
		})
	}
}

func TestCreateRawJointSteps1(t *testing.T) {
	var err error
	logger := logging.NewTestLogger(t)

	x := &xArm{
		speed:        utils.DegToRad(defaultSpeed),
		acceleration: utils.DegToRad(defaultAccel),
		moveHZ:       defaultMoveHz,
	}

	start := []float64{0, 0, 0, 0, 0, 0}
	x.model, err = MakeModelFrame("", ModelName6DOF, nil, start, false, nil, logger, 0, 0, 0)
	test.That(t, err, test.ShouldBeNil)

	positions := [][]float64{{1, 0, 0, 0, 0, 1}}

	out, err := x.createRawJointSteps(start, positions, x.moveOptions(nil, nil))
	test.That(t, err, test.ShouldBeNil)

	minMoves := (1 / x.speed) * x.moveHZ
	test.That(t, len(out), test.ShouldBeGreaterThan, minMoves)
	test.That(t, len(out), test.ShouldBeLessThan, 20+minMoves)
}

type boundaryArm struct {
	arm.Arm
	model   referenceframe.Model
	current []referenceframe.Input
}

func (a *boundaryArm) JointPositions(context.Context, map[string]interface{}) ([]referenceframe.Input, error) {
	return a.current, nil
}

func (a *boundaryArm) Kinematics(context.Context) (referenceframe.Model, error) {
	return a.model, nil
}

func TestJointBoundaryRecovery(t *testing.T) {
	t.Setenv("VIAM_MODULE_ROOT", filepath.Dir(armDir()))
	logger := logging.NewTestLogger(t)
	model, err := MakeModelFrame("right-arm", ModelName6DOF, nil, nil, true, nil, logger, 0, 0, 0)
	test.That(t, err, test.ShouldBeNil)
	// Recorded encoder feedback from a failed lift on 2026-09-17; J4 is just below -2*pi.
	current := []referenceframe.Input{158.72684808419635, -18.331457628485303, -82.17235299864426,
		-360.00044715001957, 40.55328514027774, 82.54302736490085}
	for i := range current {
		current[i] = utils.DegToRad(current[i])
	}
	goal := []referenceframe.Input{2.762922726660671, 0.2704127335697282, -1.5674003312466882,
		-6.283185307179586, 1.2969875821430585, 1.6059038470624416}
	device := &boundaryArm{model: model, current: current}
	test.That(t, arm.CheckDesiredJointPositions(context.Background(), device, goal), test.ShouldBeNil)
	_, err = model.Transform(current)
	test.That(t, err, test.ShouldBeNil)
	x := &xArm{model: model, speed: utils.DegToRad(defaultSpeed), acceleration: utils.DegToRad(defaultAccel), moveHZ: defaultMoveHz}
	steps, err := x.createRawJointSteps(current, [][]referenceframe.Input{goal}, x.moveOptions(nil, nil))
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(steps), test.ShouldBeGreaterThan, 0)
	for _, step := range steps {
		if step[3] < current[3] || step[3] > goal[3] || math.IsNaN(step[3]) {
			t.Fatalf("recovery step moved away from its target: %v", step)
		}
	}
	worse := append([]referenceframe.Input(nil), current...)
	worse[3] = math.Nextafter(current[3], math.Inf(-1))
	test.That(t, arm.CheckDesiredJointPositions(context.Background(), device, worse), test.ShouldNotBeNil)
	outside := append([]referenceframe.Input(nil), current...)
	device.current = goal
	test.That(t, arm.CheckDesiredJointPositions(context.Background(), device, outside), test.ShouldNotBeNil)
}

func TestCreateRawJointStepsLowSpeed(t *testing.T) {
	var err error
	logger := logging.NewTestLogger(t)

	x := &xArm{
		speed:        utils.DegToRad(3),
		acceleration: utils.DegToRad(defaultAccel),
		moveHZ:       defaultMoveHz,
	}

	start := []float64{0, 0, 0, 0, 0, 0}
	x.model, err = MakeModelFrame("", ModelName6DOF, nil, start, false, nil, logger, 0, 0, 0)
	test.That(t, err, test.ShouldBeNil)

	displacement := 1.0
	positions := [][]float64{{displacement, 0, 0, 0, 0, displacement}}

	out, err := x.createRawJointSteps(start, positions, x.moveOptions(nil, nil))
	test.That(t, err, test.ShouldBeNil)

	expected := (displacement / x.speed) * x.moveHZ
	// 15% band absorbs accel/decel ramp overhead.
	test.That(t, float64(len(out)), test.ShouldBeGreaterThan, 0.85*expected)
	test.That(t, float64(len(out)), test.ShouldBeLessThan, 1.15*expected)
}

func TestTgpioWord(t *testing.T) {
	test.That(t, tgpioWord(0, true), test.ShouldEqual, uint16(0x0101))  // v1 ON  pin0
	test.That(t, tgpioWord(1, false), test.ShouldEqual, uint16(0x0200)) // v1 ON  pin1
	test.That(t, tgpioWord(0, false), test.ShouldEqual, uint16(0x0100)) // v1 OFF pin0
	test.That(t, tgpioWord(1, true), test.ShouldEqual, uint16(0x0202))  // v1 OFF pin1
	test.That(t, tgpioWord(3, true), test.ShouldEqual, uint16(0x0404))  // v2 ON  pin3
	test.That(t, tgpioWord(4, false), test.ShouldEqual, uint16(0x0800)) // v2 ON  pin4
	test.That(t, tgpioWord(3, false), test.ShouldEqual, uint16(0x0400)) // v2 OFF pin3
	test.That(t, tgpioWord(4, true), test.ShouldEqual, uint16(0x0808))  // v2 OFF pin4
}

func TestTgpioDigitalParams_V1Regression(t *testing.T) {
	test.That(t, tgpioDigitalParams(0, true), test.ShouldResemble,
		[]byte{0x09, 0x0A, 0x15, 0x00, 0x80, 0x80, 0x43})
	test.That(t, tgpioDigitalParams(1, false), test.ShouldResemble,
		[]byte{0x09, 0x0A, 0x15, 0x00, 0x00, 0x00, 0x44})
	test.That(t, tgpioDigitalParams(0, false), test.ShouldResemble,
		[]byte{0x09, 0x0A, 0x15, 0x00, 0x00, 0x80, 0x43})
	test.That(t, tgpioDigitalParams(1, true), test.ShouldResemble,
		[]byte{0x09, 0x0A, 0x15, 0x00, 0x80, 0x00, 0x44})
}

func TestVacuumStateFromResponse(t *testing.T) {
	holdingV1 := []byte{0, 0, 0, 0, 0x01}
	holdingV2 := []byte{0, 0, 0, 0, 0x04}
	idle := []byte{0, 0, 0, 0, 0x00}

	got, err := vacuumStateFromResponse(holdingV1, connectionPlugin)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldBeTrue)

	got, err = vacuumStateFromResponse(holdingV2, connectionContact)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldBeTrue)

	got, err = vacuumStateFromResponse(holdingV1, connectionContact)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldBeFalse)

	got, err = vacuumStateFromResponse(idle, connectionPlugin)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldBeFalse)

	// Extra high bits set: masking (not equality) still reads as holding.
	got, err = vacuumStateFromResponse([]byte{0, 0, 0, 0, 0x05}, connectionPlugin)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldBeTrue)

	_, err = vacuumStateFromResponse([]byte{0, 0}, connectionPlugin)
	test.That(t, err, test.ShouldNotBeNil)
}

func TestVacuumPumpOnFromResponse(t *testing.T) {
	for _, tc := range []struct {
		lo   byte
		ct   connectionType
		want bool
	}{
		{0x01, connectionPlugin, true},
		{0x02, connectionPlugin, false},
		{0x00, connectionPlugin, false},
		{0x03, connectionPlugin, false},
		{0x04, connectionContact, true},
		{0x08, connectionContact, false},
		{0x01, connectionContact, false},
	} {
		got, err := vacuumPumpOnFromResponse([]byte{0, 0, 0, 0, tc.lo}, tc.ct)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldEqual, tc.want)
	}

	_, err := vacuumPumpOnFromResponse([]byte{0}, connectionPlugin)
	test.That(t, err, test.ShouldNotBeNil)
}

// TestRestoreFTSensorSkips covers the three gates that make restoreFTSensor a
// no-op: a non-F/T fault, an F/T fault while sampling was never enabled, and an
// F/T fault within the re-enable cooldown. Each must leave the cooldown slot
// untouched; a proceed would claim it (and then hit the controller).
func TestRestoreFTSensorSkips(t *testing.T) {
	logger := logging.NewTestLogger(t)
	recent := time.Now().UnixNano()

	for _, tc := range []struct {
		name    string
		code    byte
		enabled bool
		nano    int64
	}{
		{"non-F/T fault is ignored", 0x21, true, 0},
		{"F/T fault ignored when sampling was never enabled", errCodeFTOverload, false, 0},
		{"F/T fault skipped within the cooldown", errCodeFTOverload, true, recent},
	} {
		t.Run(tc.name, func(t *testing.T) {
			x := &xArm{logger: logger}
			x.ftEnabled.Store(tc.enabled)
			x.ftRestoreNano.Store(tc.nano)

			x.restoreFTSensor(context.Background(), tc.code)

			test.That(t, x.ftRestoreNano.Load(), test.ShouldEqual, tc.nano)
		})
	}
}

func TestEncodeTCPPayload(t *testing.T) {
	b := encodeTCPPayload(tcpPayload{MassKg: 0.82, CenterOfGravityMM: r3.Vector{X: 1.5, Y: -2, Z: 48}})
	test.That(t, len(b), test.ShouldEqual, 16)
	want := []float32{0.82, 1.5, -2, 48}
	for i, w := range want {
		got := math.Float32frombits(binary.LittleEndian.Uint32(b[i*4 : i*4+4]))
		test.That(t, got, test.ShouldEqual, w)
	}
}

func TestControllerError(t *testing.T) {
	test.That(t, controllerError(0x25).Error(), test.ShouldEqual, "xArm: Abnormal Motion in Manual Mode (C37)")
	test.That(t, controllerError(errCodeCollision).Error(), test.ShouldEqual, "xArm: Collision Caused Abnormal Current (C31)")
	test.That(t, controllerError(0xFE).Error(), test.ShouldEqual, "xArm: UNKNOWN ERROR (C254)")
}

func TestConfirmMode(t *testing.T) {
	ctx := context.Background()
	newArm := func(t *testing.T, s *reportStream) *xArm {
		t.Helper()
		x := &xArm{logger: logging.NewTestLogger(t), report: s, dof: 6}
		x.markStateWrite()
		// Packets stored right after must count as received after the write.
		time.Sleep(time.Millisecond)
		return x
	}
	// Outlive reportConfirmTimeout, so a test that waits it out still sees a
	// fresh packet rather than a stream that has gone stale.
	newStream := func(t *testing.T) *reportStream {
		t.Helper()
		s := newStoredReportStream(t)
		s.staleAfter = 5 * time.Second
		return s
	}
	// manualReady is an arm in manual mode with all six joints live.
	manualReady := controllerReport{Mode: manualMode, State: reportStateSleeping, EnableMask: 0x3F, BrakeMask: 0x3F}

	t.Run("report shows the mode", func(t *testing.T) {
		s := newStream(t)
		x := newArm(t, s)
		s.store(manualReady)
		test.That(t, x.confirmMode(ctx, manualMode), test.ShouldBeNil)
	})

	t.Run("report shows the mode but servos disabled after an e-stop", func(t *testing.T) {
		s := newStream(t)
		x := newArm(t, s)
		s.store(controllerReport{Mode: manualMode, State: 5})
		err := x.confirmMode(ctx, manualMode)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "reports mode 2 state 5, servos enabled 00000000")
	})

	t.Run("report shows a controller error", func(t *testing.T) {
		s := newStream(t)
		x := newArm(t, s)
		s.store(controllerReport{Mode: 0, State: 4, ErrorCode: 0x25})
		start := time.Now()
		err := x.confirmMode(ctx, manualMode)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "C37")
		test.That(t, time.Since(start), test.ShouldBeLessThan, reportConfirmTimeout)
	})

	t.Run("report shows another mode", func(t *testing.T) {
		s := newStream(t)
		x := newArm(t, s)
		s.store(controllerReport{Mode: 0, State: 4})
		err := x.confirmMode(ctx, manualMode)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "reports mode 0 state 4")
	})

	t.Run("report packet predates the mode change", func(t *testing.T) {
		s := newStream(t)
		s.store(controllerReport{Mode: 0, State: 4, ErrorCode: 0x25})
		time.Sleep(time.Millisecond)
		x := newArm(t, s)
		go func() {
			time.Sleep(100 * time.Millisecond)
			s.store(manualReady)
		}()
		test.That(t, x.confirmMode(ctx, manualMode), test.ShouldBeNil)
	})

	t.Run("no report stream", func(t *testing.T) {
		x := newArm(t, nil)
		test.That(t, x.confirmMode(ctx, manualMode), test.ShouldBeNil)
	})

	t.Run("cancelled context", func(t *testing.T) {
		s := newStream(t)
		x := newArm(t, s)
		s.store(controllerReport{Mode: 0})
		cctx, cancel := context.WithCancel(ctx)
		cancel()
		test.That(t, x.confirmMode(cctx, manualMode), test.ShouldBeError, context.Canceled)
	})
}

func TestSupportsRealJointStates(t *testing.T) {
	for fw, want := range map[string]bool{
		"2.8.2":   true,
		"1.9.110": true,
		"1.10.0":  true,
		"1.9.109": false,
		"1.8.200": false,
		"":        false,
		"2.8":     false,
		"v2.8.2":  false,
		"2.x.2":   false,
	} {
		test.That(t, supportsRealJointStates(fw), test.ShouldEqual, want)
	}
}

func TestJointPosParams(t *testing.T) {
	test.That(t, jointPosParams(true), test.ShouldResemble, []byte{1})
	test.That(t, jointPosParams(false), test.ShouldBeNil)
}
