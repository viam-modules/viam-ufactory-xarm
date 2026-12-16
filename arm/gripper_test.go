package arm

import (
	"context"
	"fmt"
	"math"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/test"
)

func TestGripperConfigValidateConnectionType(t *testing.T) {
	base := func(ct string) *GripperConfig {
		return &GripperConfig{Arm: "a", ConnectionType: ct}
	}
	for _, ok := range []string{"", "plugin", "contact"} {
		_, _, err := base(ok).Validate("p")
		test.That(t, err, test.ShouldBeNil)
	}
	_, _, err := base("wired").Validate("p")
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "connection_type")
}

func TestGripperConfigValidateVersionAndForce(t *testing.T) {
	_, _, err := (&GripperConfig{Arm: "a", GripperVersion: "G3"}).Validate("p")
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "gripper_version")

	_, _, err = (&GripperConfig{Arm: "a", GripperForce: 101}).Validate("p")
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "gripper_force")
}

func TestGripperConfigValidateVacuumSealTimeout(t *testing.T) {
	_, _, err := (&GripperConfig{Arm: "a", VacuumSealTimeoutMS: 500}).Validate("p")
	test.That(t, err, test.ShouldBeNil)

	_, _, err = (&GripperConfig{Arm: "a", VacuumSealTimeoutMS: -1}).Validate("p")
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "vacuum_seal_timeout_ms")
}

func TestAtMoveG2Goal(t *testing.T) {
	for _, tc := range []struct {
		name   string
		status uint16
		pos    int
		goal   int
		want   bool
	}{
		// Open on already-open jaws: stopped at ~838 for a goal of 840 -> done.
		{"open already open", gripperStateStop, 838, fullyOpenPosition, true},
		{"open just under tolerance", gripperStateStop, fullyOpenPosition - gripperGoalTolerance, fullyOpenPosition, true},
		// Open from closed: stopped near 0 but far from 840 -> must move.
		{"open from closed", gripperStateStop, 2, fullyOpenPosition, false},
		// Grab on jaws already closed on nothing: stopped near 0 for a goal of 0 -> done.
		{"grab already closed on nothing", gripperStateStop, -1, 0, true},
		// Grab holding an object: object-detected keeps the full write+wait path.
		{"grab object detected at goal", gripperStateDetected, 0, 0, false},
		// Mid-move and fault never short-circuit.
		{"in motion", gripperStateMotion, fullyOpenPosition, fullyOpenPosition, false},
		{"fault at goal", gripperStateFault, fullyOpenPosition, fullyOpenPosition, false},
		// Just outside tolerance still moves.
		{"just outside tolerance", gripperStateStop, fullyOpenPosition - gripperGoalTolerance - 1, fullyOpenPosition, false},
	} {
		t.Run(tc.name, func(t *testing.T) {
			test.That(t, atMoveG2Goal(tc.status, tc.pos, tc.goal), test.ShouldEqual, tc.want)
		})
	}
}

// newTestGripper returns a standard gripper on a fakeGripperBus whose jaws start at
// startPos and move at rate units per second.
func newTestGripper(t *testing.T, submodel string, startPos, rate float64) (*myGripper, *fakeGripperBus) {
	t.Helper()
	bus := &fakeGripperBus{pos: startPos, target: startPos, rate: rate}
	logger := logging.NewTestLogger(t)
	x := &xArm{logger: logger}
	x.gripperConn = newModbusConn(bus.serve(t), logger, nil)
	x.cmdConn = x.gripperConn
	t.Cleanup(func() {
		x.gripperConn.lock.Lock()
		defer x.gripperConn.lock.Unlock()
		_ = x.gripperConn.close()
	})
	return &myGripper{
		arm:      x,
		opMgr:    operation.NewSingleOperationManager(),
		detected: detectedGripper{kind: gripperKindStandard, submodel: submodel},
		speed:    defaultGripperSpeedG2,
		force:    defaultGripperForceG2,
		logger:   logger,
	}, bus
}

func isMoving(t *testing.T, g *myGripper) bool {
	t.Helper()
	m, err := g.IsMoving(context.Background())
	test.That(t, err, test.ShouldBeNil)
	return m
}

func waitFor(t *testing.T, what string, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for !cond() {
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for %s", what)
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func waitForTargets(t *testing.T, bus *fakeGripperBus, n int) {
	t.Helper()
	waitFor(t, "target write", func() bool { return len(bus.targets()) >= n })
}

func startMove(fn func() error) <-chan error {
	ch := make(chan error, 1)
	go func() { ch <- fn() }()
	return ch
}

func awaitMove(t *testing.T, ch <-chan error) error {
	t.Helper()
	select {
	case err := <-ch:
		return err
	case <-time.After(10 * time.Second):
		t.Fatal("move did not return")
		return nil
	}
}

func TestPercentPositionMapping(t *testing.T) {
	for _, tc := range []struct {
		closed  int
		percent float64
		pos     int
	}{
		{2, 0, 2},
		{2, 0.5, 421},
		{2, 1, fullyOpenPosition},
		{0, 0, 0},
		{0, 0.25, 210},
		{0, 1, fullyOpenPosition},
	} {
		t.Run(fmt.Sprintf("%d/%v", tc.closed, tc.percent), func(t *testing.T) {
			test.That(t, percentToPosition(tc.closed, tc.percent), test.ShouldEqual, tc.pos)
			test.That(t, positionToPercent(tc.closed, tc.pos), test.ShouldAlmostEqual, tc.percent, 0.002)
		})
	}
	for _, closed := range []int{0, 2} {
		test.That(t, positionToPercent(closed, closed-5), test.ShouldEqual, 0)
		test.That(t, positionToPercent(closed, fullyOpenPosition+10), test.ShouldEqual, 1)
	}
}

func TestGripperSetPercentOpenMapping(t *testing.T) {
	for _, tc := range []struct {
		submodel string
		percent  float64
		want     int
	}{
		{submodelG1, 0, 2},
		{submodelG1, 0.5, 421},
		{submodelG1, 1, fullyOpenPosition},
		{submodelG2, 0, 0},
		{submodelG2, 0.5, 420},
		{submodelG2, 1, fullyOpenPosition},
	} {
		t.Run(fmt.Sprintf("%s/%v", tc.submodel, tc.percent), func(t *testing.T) {
			g, bus := newTestGripper(t, tc.submodel, 300, 5000)
			test.That(t, g.SetPercentOpen(context.Background(), tc.percent, nil), test.ShouldBeNil)
			test.That(t, bus.targets(), test.ShouldResemble, []int{tc.want})
			// A plain position move on both generations, never the G2 force block.
			writes := bus.take()
			test.That(t, writes[len(writes)-1].addr, test.ShouldEqual, gripperTargetPosReg)
			test.That(t, isMoving(t, g), test.ShouldBeFalse)

			got, err := g.PercentOpen(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, got, test.ShouldAlmostEqual, tc.percent, 0.002)
		})
	}
}

func TestGripperPercentOpenClamps(t *testing.T) {
	for _, tc := range []struct{ pos, want float64 }{{-1, 0}, {0, 0}, {850, 1}} {
		g, _ := newTestGripper(t, submodelG1, tc.pos, 0)
		got, err := g.PercentOpen(context.Background(), nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldEqual, tc.want)
	}
}

func TestGripperSetPercentOpenRange(t *testing.T) {
	g, bus := newTestGripper(t, submodelG1, 300, 5000)
	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1)} {
		err := g.SetPercentOpen(context.Background(), p, nil)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "percent_open")
	}
	test.That(t, bus.take(), test.ShouldBeEmpty)
}

func TestGripperProperties(t *testing.T) {
	props, err := (&myGripper{}).Properties(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeTrue)

	// The binary grippers leave percent open to viam-server's Grab/Open fallback.
	for name, g := range map[string]gripper.Gripper{
		ModelNameGripperLite:   &myGripperLite{},
		ModelNameVacuumGripper: &myVacuumGripper{},
	} {
		t.Run(name, func(t *testing.T) {
			props, err := g.Properties(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, props.PercentOpenSupported, test.ShouldBeFalse)
			test.That(t, g.SetPercentOpen(context.Background(), 0.5, nil), test.ShouldEqual, rdkgrpc.UnimplementedError)
			_, err = g.PercentOpen(context.Background(), nil)
			test.That(t, err, test.ShouldEqual, rdkgrpc.UnimplementedError)
		})
	}
}

func TestGripperNewerSetPercentOpenReplacesOlder(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			g, bus := newTestGripper(t, submodel, 0, 500)
			older := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
			waitForTargets(t, bus, 1)
			newer := startMove(func() error { return g.SetPercentOpen(context.Background(), 0.25, nil) })

			test.That(t, awaitMove(t, older), test.ShouldBeError, context.Canceled)
			test.That(t, awaitMove(t, newer), test.ShouldBeNil)
			test.That(t, bus.targets(), test.ShouldResemble, []int{fullyOpenPosition, percentToPosition(g.closedPosition(), 0.25)})
			waitFor(t, "IsMoving to clear", func() bool { return !isMoving(t, g) })
		})
	}
}

func TestGripperContextCancel(t *testing.T) {
	g, bus := newTestGripper(t, submodelG1, 0, 200)
	ctx, cancel := context.WithCancel(context.Background())
	open := startMove(func() error { return g.Open(ctx, nil) })
	waitForTargets(t, bus, 1)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)
	cancelled := time.Now()
	cancel()
	test.That(t, awaitMove(t, open), test.ShouldBeError, context.Canceled)
	test.That(t, time.Since(cancelled), test.ShouldBeLessThan, 500*time.Millisecond)
	test.That(t, bus.targets(), test.ShouldResemble, []int{fullyOpenPosition})
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperStopCancelsMoveAndHolds(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			g, bus := newTestGripper(t, submodel, 0, 200)
			open := startMove(func() error { return g.Open(context.Background(), nil) })
			waitForTargets(t, bus, 1)
			waitFor(t, "jaws to travel", func() bool { return bus.position() > 20 })
			test.That(t, isMoving(t, g), test.ShouldBeTrue)

			stopped := time.Now()
			test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
			test.That(t, awaitMove(t, open), test.ShouldBeError, context.Canceled)
			test.That(t, time.Since(stopped), test.ShouldBeLessThan, time.Second)

			// The hold lands after the cancelled move's target, where the jaws were.
			targets := bus.targets()
			test.That(t, targets, test.ShouldHaveLength, 2)
			test.That(t, targets[0], test.ShouldEqual, fullyOpenPosition)
			test.That(t, targets[1], test.ShouldBeLessThan, fullyOpenPosition/2)
			waitFor(t, "jaws to settle at the hold", func() bool { return bus.position() == float64(targets[1]) })
			test.That(t, isMoving(t, g), test.ShouldBeFalse)
		})
	}
}

func posWrite(pos uint32) gripperWrite {
	return gripperWrite{addr: gripperTargetPosReg, values: []uint16{uint16(pos >> 16), uint16(pos & 0xFFFF)}}
}

// positionSetupAfterForce is what the first position move after a force-block
// move writes before its target: clear FnC00, restore Fn303, enable, position mode.
func positionSetupAfterForce(speed uint16) []gripperWrite {
	return []gripperWrite{
		{addr: gripperControlModeReg, values: []uint16{0}},
		{addr: gripperSpeedReg, values: []uint16{speed}},
		{addr: gripperEnableReg, values: []uint16{1}},
		{addr: gripperModeReg, values: []uint16{0}},
	}
}

func TestGripperG2GrabThenSetPercentOpenSwitchesModeOnce(t *testing.T) {
	ctx := context.Background()
	g, bus := newTestGripper(t, submodelG2, 300, 5000)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)
	x.gripperSpeed.Store(1234) // as if gripper_speed or set_gripper_speed had written Fn303

	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeTrue)

	bus.take()
	test.That(t, g.SetPercentOpen(ctx, 0.5, nil), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, append(positionSetupAfterForce(1234), posWrite(420)))
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeFalse)

	test.That(t, g.SetPercentOpen(ctx, 0.6, nil), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, []gripperWrite{posWrite(504)})
}

func TestGripperG2SetPercentOpenThenGrabUsesForceBlock(t *testing.T) {
	ctx := context.Background()
	g, bus := newTestGripper(t, submodelG2, 300, 5000)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)

	test.That(t, g.SetPercentOpen(ctx, 0.5, nil), test.ShouldBeNil)
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeFalse)

	bus.take()
	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, []gripperWrite{
		{addr: gripperControlModeReg, values: []uint16{0}},
		{addr: gripperControlModeReg, values: []uint16{1, g.speed, g.force, 0, 0}},
	})
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeTrue)
	test.That(t, bus.position(), test.ShouldEqual, 0)

	// And back: the next proportional move leaves force mode again before its target.
	test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
	writes := bus.take()
	test.That(t, writes[0], test.ShouldResemble, gripperWrite{addr: gripperControlModeReg, values: []uint16{0}})
	test.That(t, writes[len(writes)-1], test.ShouldResemble, posWrite(fullyOpenPosition))
}

// A streamed G2 SetPercentOpen must not touch the control mode per call: that is
// what restarted the grasp on every retarget and kept the jaws from moving.
func TestGripperG2SetPercentOpenStreamSetsUpOnce(t *testing.T) {
	const calls = 10
	ctx := context.Background()
	g, bus := newTestGripper(t, submodelG2, 300, 2000)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)
	x.gripperSpeed.Store(1234)
	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)

	bus.take()
	results := make([]<-chan error, calls)
	for i := range calls {
		results[i] = startMove(func() error { return g.SetPercentOpen(ctx, 0.2+0.06*float64(i), nil) })
		waitForTargets(t, bus, i+1)
	}
	for i := range calls - 1 {
		test.That(t, awaitMove(t, results[i]), test.ShouldBeError, context.Canceled)
	}
	test.That(t, awaitMove(t, results[calls-1]), test.ShouldBeNil)

	writes := bus.take()
	setup := positionSetupAfterForce(1234)
	test.That(t, writes[:len(setup)], test.ShouldResemble, setup)
	test.That(t, writes[len(setup):], test.ShouldHaveLength, calls)
	for _, w := range writes[len(setup):] {
		test.That(t, w.addr, test.ShouldEqual, gripperTargetPosReg)
	}
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

// forwardingArm answers the commands the gripper forwards to the arm without touching hardware.
type forwardingArm struct {
	arm.Arm
}

func (a *forwardingArm) DoCommand(context.Context, map[string]any) (map[string]any, error) {
	return map[string]any{"ok": true}, nil
}

func TestGripperDeprecatedPositionCommands(t *testing.T) {
	g, _ := newTestGripper(t, submodelG1, 300, 5000)
	logger, logs := logging.NewObservedTestLogger(t)
	g.logger = logger
	for range 2 {
		resp, err := g.DoCommand(context.Background(), map[string]any{"get": true})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldHaveLength, 2)
		test.That(t, resp["pos"], test.ShouldEqual, 300)
		test.That(t, resp["deprecated"], test.ShouldEqual, `DoCommand "get" is deprecated and will be removed in a future release; `+
			`use the gripper API's SetPercentOpen and GetPercentOpen instead`)

		resp, err = g.DoCommand(context.Background(), map[string]any{"set": 300.0})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldHaveLength, 2)
		test.That(t, resp["position"], test.ShouldEqual, 300)
		test.That(t, resp["deprecated"], test.ShouldContainSubstring, `DoCommand "set" is deprecated and will be removed`)
	}
	// One warning per instance, naming the first command used.
	warnings := logs.FilterMessageSnippet("deprecated")
	test.That(t, warnings.Len(), test.ShouldEqual, 1)
	test.That(t, warnings.All()[0].Message, test.ShouldContainSubstring, `"get"`)

	g.arm = &forwardingArm{Arm: g.arm}
	for _, cmd := range []map[string]any{
		{setGripperSpeedKey: 2000.0},
		{getGripperSpeedKey: true},
		{grabWithTorqueKey: map[string]any{}},
	} {
		resp, err := g.DoCommand(context.Background(), cmd)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldNotContainKey, "deprecated")
	}
}

func TestG2MoveIgnored(t *testing.T) {
	for _, tc := range []struct {
		name   string
		status uint16
		pos    int
		goal   int
		want   bool
	}{
		{"open already open", gripperStateStop, 838, fullyOpenPosition, false},
		// Cappuccina: the force-control open was accepted and the jaws stayed closed on nothing.
		{"open stuck closed on nothing", gripperStateStop, 356, fullyOpenPosition, true},
		// The jaws stay shut on the item they hold.
		{"open stuck holding", gripperStateDetected, 577, fullyOpenPosition, true},
		{"grab already holding", gripperStateDetected, 577, 0, false},
		{"grab already closed on nothing", gripperStateStop, 3, 0, false},
		{"grab stuck open", gripperStateStop, 840, 0, true},
	} {
		t.Run(tc.name, func(t *testing.T) {
			test.That(t, g2MoveIgnored(tc.status, tc.pos, tc.goal), test.ShouldEqual, tc.want)
		})
	}
}
