package arm

import (
	"context"
	"fmt"
	"math"
	"runtime"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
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

func TestGripperStopCancelsMove(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 0, 200)
			g := newTestGripper(t, bus, submodel)

			open := startMove(func() error { return g.Open(context.Background(), nil) })
			waitForTargets(t, bus, 1)
			waitFor(t, "jaws to travel", func() bool { return bus.position() > 20 })
			test.That(t, isMoving(t, g), test.ShouldBeTrue)

			stopped := time.Now()
			test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
			r := awaitMove(t, open)
			shouldBeCanceled(t, r.err)
			test.That(t, time.Since(stopped), test.ShouldBeLessThan, time.Second)

			targets := bus.targets()
			test.That(t, targets, test.ShouldHaveLength, 2)
			test.That(t, targets[0], test.ShouldEqual, fullyOpenPosition)
			test.That(t, targets[1], test.ShouldBeLessThan, fullyOpenPosition/2)
			time.Sleep(200 * time.Millisecond)
			test.That(t, bus.position(), test.ShouldEqual, float64(targets[1]))
			test.That(t, isMoving(t, g), test.ShouldBeFalse)
		})
	}
}

func TestGripperStopCancelsSetDoCommand(t *testing.T) {
	bus := newFakeGripperBus(t, 0, 200)
	g := newTestGripper(t, bus, submodelG1)

	set := startMove(func() error {
		_, err := g.DoCommand(context.Background(), map[string]any{"set": 800.0})
		return err
	})
	waitForTargets(t, bus, 1)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	shouldBeCanceled(t, awaitMove(t, set).err)
	waitForTargets(t, bus, 2)
	test.That(t, bus.targets(), test.ShouldHaveLength, 2)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperStopWhenIdleWritesNothing(t *testing.T) {
	bus := newFakeGripperBus(t, 400, 200)
	g := newTestGripper(t, bus, submodelG1)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, bus.writeCount(), test.ShouldEqual, 0)
}

func TestGripperNewMoveSupersedesOld(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 0, 300)
			g := newTestGripper(t, bus, submodel)
			move := g.goToPosition
			if submodel == submodelG2 {
				move = func(ctx context.Context, goal int) (int, error) {
					_, err := g.moveG2(ctx, goal)
					return 0, err
				}
			}

			a := startMove(func() error { _, err := move(context.Background(), 800); return err })
			waitForTargets(t, bus, 1)

			// Sample IsMoving across the handoff, until B's target is on the bus.
			var sawIdle atomic.Bool
			sampled := make(chan struct{})
			go func() {
				defer close(sampled)
				for len(bus.targets()) < 2 {
					if m, err := g.IsMoving(context.Background()); err == nil && !m {
						sawIdle.Store(true)
					}
				}
			}()

			b := startMove(func() error { _, err := move(context.Background(), 100); return err })
			ra := awaitMove(t, a)
			shouldBeCanceled(t, ra.err)
			<-sampled
			rb := awaitMove(t, b)

			test.That(t, rb.err, test.ShouldBeNil)
			test.That(t, sawIdle.Load(), test.ShouldBeFalse)
			test.That(t, bus.targets(), test.ShouldResemble, []int{800, 100})
			test.That(t, bus.position(), test.ShouldAlmostEqual, 100, gripperGoalTolerance)
			test.That(t, isMoving(t, g), test.ShouldBeFalse)
		})
	}
}

func TestGripperContextCancel(t *testing.T) {
	bus := newFakeGripperBus(t, 0, 200)
	g := newTestGripper(t, bus, submodelG1)

	ctx, cancel := context.WithCancel(context.Background())
	open := startMove(func() error { return g.Open(ctx, nil) })
	waitForTargets(t, bus, 1)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)
	cancelled := time.Now()
	cancel()
	shouldBeCanceled(t, awaitMove(t, open).err)
	test.That(t, time.Since(cancelled), test.ShouldBeLessThan, 500*time.Millisecond)
	test.That(t, bus.targets(), test.ShouldResemble, []int{fullyOpenPosition})
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperIsMovingFalseAfterSettle(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 0, 5000)
			g := newTestGripper(t, bus, submodel)
			test.That(t, g.Open(context.Background(), nil), test.ShouldBeNil)
			test.That(t, bus.position(), test.ShouldAlmostEqual, fullyOpenPosition)
			test.That(t, isMoving(t, g), test.ShouldBeFalse)
		})
	}
}

func TestGripperG2StopAfterCancelHoldsTravellingJaws(t *testing.T) {
	bus := newFakeGripperBus(t, 0, 200)
	g := newTestGripper(t, bus, submodelG2)

	ctx, cancel := context.WithCancel(context.Background())
	open := startMove(func() error { return g.Open(ctx, nil) })
	waitForTargets(t, bus, 1)
	cancel()
	shouldBeCanceled(t, awaitMove(t, open).err)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)

	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, bus.targets(), test.ShouldHaveLength, 2)
	test.That(t, bus.targets()[1], test.ShouldBeLessThan, fullyOpenPosition/2)
	// Stopping a force-mode move holds through the force block, keeping the force limit.
	writes := bus.writesFrom(0)
	test.That(t, writes[len(writes)-1].addr, test.ShouldEqual, gripperControlModeReg)
	test.That(t, writes[len(writes)-1].values, test.ShouldHaveLength, gripperForceControlRegs)
	waitFor(t, "jaws to settle at the hold", func() bool { return !isMoving(t, g) })
}

func TestGripperG1StopAfterCancelHoldsTravellingJaws(t *testing.T) {
	bus := newFakeGripperBus(t, 0, 200)
	g := newTestGripper(t, bus, submodelG1)

	ctx, cancel := context.WithCancel(context.Background())
	open := startMove(func() error { return g.Open(ctx, nil) })
	waitForTargets(t, bus, 1)
	waitFor(t, "jaws to travel", func() bool { return bus.position() > 20 })
	cancel()
	shouldBeCanceled(t, awaitMove(t, open).err)

	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	targets := bus.targets()
	test.That(t, targets, test.ShouldHaveLength, 2)
	test.That(t, targets[1], test.ShouldBeLessThan, fullyOpenPosition/2)
	time.Sleep(200 * time.Millisecond)
	test.That(t, bus.position(), test.ShouldEqual, float64(targets[1]))

	writes := bus.writeCount()
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, bus.writeCount(), test.ShouldEqual, writes)
}

func TestGripperStopAfterSettledMoveWritesNothing(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 0, 5000)
			g := newTestGripper(t, bus, submodel)
			test.That(t, g.Open(context.Background(), nil), test.ShouldBeNil)
			writes := bus.writeCount()
			test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
			test.That(t, bus.writeCount(), test.ShouldEqual, writes)
		})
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
			bus := newFakeGripperBus(t, 300, 5000)
			g := newTestGripper(t, bus, tc.submodel)
			test.That(t, g.SetPercentOpen(context.Background(), tc.percent, nil), test.ShouldBeNil)
			targets := bus.targets()
			test.That(t, targets[len(targets)-1], test.ShouldEqual, tc.want)
			// A plain position move on both generations, never the G2 force block.
			writes := bus.writesFrom(0)
			test.That(t, writeAddrs(writes), test.ShouldNotContain, gripperControlModeReg)
			test.That(t, writes[len(writes)-1].addr, test.ShouldEqual, gripperTargetPosReg)

			got, err := g.PercentOpen(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, got, test.ShouldAlmostEqual, tc.percent, 0.002)
		})
	}
}

func TestGripperPercentOpenEndpointsMatchOpenAndGrab(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 300, 5000)
			g := newTestGripper(t, bus, submodel)
			test.That(t, g.Open(context.Background(), nil), test.ShouldBeNil)
			_, err := g.Grab(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, g.SetPercentOpen(context.Background(), 1, nil), test.ShouldBeNil)
			test.That(t, g.SetPercentOpen(context.Background(), 0, nil), test.ShouldBeNil)
			targets := bus.targets()
			test.That(t, targets[2], test.ShouldEqual, targets[0])
			test.That(t, targets[3], test.ShouldEqual, targets[1])
		})
	}
}

func TestGripperPercentOpenClamps(t *testing.T) {
	for _, tc := range []struct {
		pos  float64
		want float64
	}{{-1, 0}, {0, 0}, {850, 1}} {
		bus := newFakeGripperBus(t, tc.pos, 0)
		g := newTestGripper(t, bus, submodelG1)
		got, err := g.PercentOpen(context.Background(), nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldEqual, tc.want)
	}
}

func TestGripperSetPercentOpenRange(t *testing.T) {
	bus := newFakeGripperBus(t, 300, 5000)
	g := newTestGripper(t, bus, submodelG1)
	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1)} {
		err := g.SetPercentOpen(context.Background(), p, nil)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "percent_open")
	}
	test.That(t, bus.writeCount(), test.ShouldEqual, 0)
}

func TestGripperProperties(t *testing.T) {
	for name, g := range map[string]gripper.Gripper{
		ModelNameGripper:           &myGripper{},
		ModelNameGripperLite:       &myGripperLite{},
		ModelNameVacuumGripper:     &myVacuumGripper{},
		ModelNameVacuumGripperLite: &myVacuumGripper{},
	} {
		t.Run(name, func(t *testing.T) {
			props, err := g.Properties(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, props.PercentOpenSupported, test.ShouldBeTrue)
		})
	}
}

func TestGripperStopCancelsSetPercentOpen(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 0, 200)
			g := newTestGripper(t, bus, submodel)
			set := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
			waitForTargets(t, bus, 1)
			test.That(t, isMoving(t, g), test.ShouldBeTrue)
			test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
			shouldBeCanceled(t, awaitMove(t, set).err)
			test.That(t, bus.targets(), test.ShouldHaveLength, 2)
			waitFor(t, "jaws to settle at the hold", func() bool { return !isMoving(t, g) })
		})
	}
}

func TestGripperSetPercentOpenStreaming(t *testing.T) {
	const calls = 300
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 300, 2000)
			g := newTestGripper(t, bus, submodel)
			_, err := g.PercentOpen(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			baseline := runtime.NumGoroutine()

			results := make([]<-chan moveResult, calls)
			percent := func(i int) float64 { return 0.2 + 0.6*float64(i%10)/10 }
			for i := range calls {
				results[i] = startMove(func() error { return g.SetPercentOpen(context.Background(), percent(i), nil) })
				waitForTargets(t, bus, i+1)
			}
			for i := range calls - 1 {
				shouldBeCanceled(t, awaitMove(t, results[i]).err)
			}
			test.That(t, awaitMove(t, results[calls-1]).err, test.ShouldBeNil)

			targets := bus.targets()
			test.That(t, targets, test.ShouldHaveLength, calls)
			closed := g.closedPosition()
			last := closed + int(math.Round(percent(calls-1)*float64(fullyOpenPosition-closed)))
			test.That(t, targets[calls-1], test.ShouldEqual, last)
			test.That(t, isMoving(t, g), test.ShouldBeFalse)
			test.That(t, g.motion.moving.Load(), test.ShouldEqual, 0)
			waitFor(t, "goroutines to exit", func() bool { return runtime.NumGoroutine() <= baseline })
		})
	}
}

func TestGripperPositionDoCommandDeprecationWarnsOnce(t *testing.T) {
	bus := newFakeGripperBus(t, 300, 5000)
	g := newTestGripper(t, bus, submodelG1)
	logger, logs := logging.NewObservedTestLogger(t)
	g.logger = logger
	for range 2 {
		_, err := g.DoCommand(context.Background(), map[string]any{"get": true})
		test.That(t, err, test.ShouldBeNil)
		_, err = g.DoCommand(context.Background(), map[string]any{"set": 400.0})
		test.That(t, err, test.ShouldBeNil)
	}
	warnings := logs.FilterMessageSnippet("deprecated")
	test.That(t, warnings.Len(), test.ShouldEqual, 1)
	msg := warnings.All()[0].Message
	test.That(t, msg, test.ShouldContainSubstring, `"get"`)
	test.That(t, msg, test.ShouldContainSubstring, "will be removed in a future release")
	test.That(t, msg, test.ShouldContainSubstring, "SetPercentOpen and GetPercentOpen")
}

func TestGripperSetDoCommandMatchesSetPercentOpen(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		for _, p := range []float64{0, 0.5, 1} {
			t.Run(fmt.Sprintf("%s/%v", submodel, p), func(t *testing.T) {
				viaAPI := newFakeGripperBus(t, 300, 5000)
				g := newTestGripper(t, viaAPI, submodel)
				test.That(t, g.SetPercentOpen(context.Background(), p, nil), test.ShouldBeNil)

				viaCmd := newFakeGripperBus(t, 300, 5000)
				gc := newTestGripper(t, viaCmd, submodel)
				closed := gc.closedPosition()
				native := closed + int(math.Round(p*float64(fullyOpenPosition-closed)))
				resp, err := gc.DoCommand(context.Background(), map[string]any{"set": float64(native)})
				test.That(t, err, test.ShouldBeNil)
				test.That(t, resp["position"], test.ShouldEqual, native)

				test.That(t, viaCmd.writes, test.ShouldResemble, viaAPI.writes)

				get, err := gc.DoCommand(context.Background(), map[string]any{"get": true})
				test.That(t, err, test.ShouldBeNil)
				percent, err := gc.PercentOpen(context.Background(), nil)
				test.That(t, err, test.ShouldBeNil)
				test.That(t, percent, test.ShouldAlmostEqual, float64(get["pos"].(int)-closed)/float64(fullyOpenPosition-closed))
				test.That(t, percent, test.ShouldAlmostEqual, p, 0.002)
			})
		}
	}
}

func TestGripperSetDoCommandAboveOpen(t *testing.T) {
	for _, submodel := range []string{submodelG1, submodelG2} {
		t.Run(submodel, func(t *testing.T) {
			bus := newFakeGripperBus(t, 300, 5000)
			g := newTestGripper(t, bus, submodel)
			resp, err := g.DoCommand(context.Background(), map[string]any{"set": 850.0})
			test.That(t, err, test.ShouldBeNil)
			test.That(t, resp["position"], test.ShouldEqual, 850)
			test.That(t, bus.targets(), test.ShouldResemble, []int{850})
			percent, err := g.PercentOpen(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, percent, test.ShouldEqual, 1.0)
		})
	}
}

func newTestGripperLite(t *testing.T) (*myGripperLite, *recordingArm) {
	t.Helper()
	a := &recordingArm{}
	return &myGripperLite{arm: a, logger: logging.NewTestLogger(t)}, a
}

func TestGripperLitePercentOpenMatchesGrabAndOpen(t *testing.T) {
	ctx := context.Background()
	grabbed, grabArm := newTestGripperLite(t)
	_, err := grabbed.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	opened, openArm := newTestGripperLite(t)
	test.That(t, opened.Open(ctx, nil), test.ShouldBeNil)

	for _, tc := range []struct {
		percent float64
		want    map[string]any
	}{
		{0, grabArm.commands()[0]},
		{0.49, grabArm.commands()[0]},
		{0.5, openArm.commands()[0]},
		{1, openArm.commands()[0]},
	} {
		g, a := newTestGripperLite(t)
		test.That(t, g.SetPercentOpen(ctx, tc.percent, nil), test.ShouldBeNil)
		test.That(t, a.commands(), test.ShouldResemble, []map[string]any{tc.want})
	}
}

func TestGripperLitePercentOpenReadbackAndStop(t *testing.T) {
	ctx := context.Background()
	g, a := newTestGripperLite(t)
	_, err := g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldNotBeNil)

	test.That(t, g.SetPercentOpen(ctx, 0.2, nil), test.ShouldBeNil)
	got, err := g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldEqual, 0.0)

	test.That(t, g.SetPercentOpen(ctx, 0.7, nil), test.ShouldBeNil)
	got, err = g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldEqual, 1.0)

	test.That(t, g.Stop(ctx, nil), test.ShouldBeNil)
	test.That(t, a.actions(), test.ShouldResemble, []string{gripperLiteActionClose, gripperLiteActionOpen, gripperLiteActionStop})
	_, err = g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, isMovingAny(t, g), test.ShouldBeFalse)
}

func TestGripperLiteSetPercentOpenRange(t *testing.T) {
	g, a := newTestGripperLite(t)
	for _, p := range []float64{math.NaN(), -0.01, 1.01} {
		test.That(t, g.SetPercentOpen(context.Background(), p, nil), test.ShouldNotBeNil)
	}
	test.That(t, a.commands(), test.ShouldBeEmpty)
}

func TestGripperLiteSetPercentOpenStreaming(t *testing.T) {
	const calls = 300
	g, a := newTestGripperLite(t)
	baseline := runtime.NumGoroutine()
	errs := make([]error, calls)
	var wg sync.WaitGroup
	for i := range calls {
		wg.Add(1)
		go func() {
			defer wg.Done()
			errs[i] = g.SetPercentOpen(context.Background(), float64(i%2), nil)
		}()
	}
	wg.Wait()
	for _, err := range errs {
		if err != nil {
			shouldBeCanceled(t, err)
		}
	}
	test.That(t, g.SetPercentOpen(context.Background(), 1, nil), test.ShouldBeNil)
	actions := a.actions()
	test.That(t, actions[len(actions)-1], test.ShouldEqual, gripperLiteActionOpen)
	got, err := g.PercentOpen(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldEqual, 1.0)
	test.That(t, isMovingAny(t, g), test.ShouldBeFalse)
	waitFor(t, "goroutines to exit", func() bool { return runtime.NumGoroutine() <= baseline })
}

// registered waits until a command newer than the one owning prev has entered the guard.
func registered(t *testing.T, l *latestWins, prev *pendingCmd) *pendingCmd {
	t.Helper()
	var cur *pendingCmd
	waitFor(t, "command to enter the guard", func() bool {
		l.mu.Lock()
		defer l.mu.Unlock()
		cur = l.cur
		return cur != nil && cur != prev
	})
	return cur
}

func TestGripperOlderWaiterNeverOverwritesNewer(t *testing.T) {
	bus := newFakeGripperBus(t, 0, 5000)
	g := newTestGripper(t, bus, submodelG1)
	gated, release := bus.holdTargetWrites()

	a := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
	<-gated
	dA := registered(t, &g.motion, nil)
	b := startMove(func() error { return g.SetPercentOpen(context.Background(), 0, nil) })
	dB := registered(t, &g.motion, dA)
	c := startMove(func() error { return g.SetPercentOpen(context.Background(), 0.5, nil) })
	registered(t, &g.motion, dB)
	release()

	shouldBeCanceled(t, awaitMove(t, a).err)
	shouldBeCanceled(t, awaitMove(t, b).err)
	test.That(t, awaitMove(t, c).err, test.ShouldBeNil)
	test.That(t, bus.targets(), test.ShouldResemble, []int{fullyOpenPosition, 421})
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperBurstLastEnteredWins(t *testing.T) {
	const calls = 50
	bus := newFakeGripperBus(t, 0, 5000)
	g := newTestGripper(t, bus, submodelG1)
	results := make([]<-chan moveResult, calls)
	var prev *pendingCmd
	for i := range calls {
		results[i] = startMove(func() error { return g.SetPercentOpen(context.Background(), float64(i)/calls, nil) })
		prev = registered(t, &g.motion, prev)
	}
	for i := range calls - 1 {
		shouldBeCanceled(t, awaitMove(t, results[i]).err)
	}
	test.That(t, awaitMove(t, results[calls-1]).err, test.ShouldBeNil)
	targets := bus.targets()
	test.That(t, targets[len(targets)-1], test.ShouldEqual, 2+int(math.Round(float64(calls-1)/calls*838)))
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperDeprecatedCommandResponses(t *testing.T) {
	bus := newFakeGripperBus(t, 300, 5000)
	g := newTestGripper(t, bus, submodelG1)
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

// forwardingArm answers the commands the gripper forwards to the arm without touching hardware.
type forwardingArm struct {
	arm.Arm
}

func (a *forwardingArm) DoCommand(context.Context, map[string]any) (map[string]any, error) {
	return map[string]any{"ok": true}, nil
}

func TestGripperBurstBehindHeldMoveLastEnteredWins(t *testing.T) {
	const calls = 50
	bus := newFakeGripperBus(t, 0, 5000)
	g := newTestGripper(t, bus, submodelG1)
	gated, release := bus.holdTargetWrites()

	held := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
	<-gated
	prev := registered(t, &g.motion, nil)
	results := make([]<-chan moveResult, calls)
	for i := range calls {
		results[i] = startMove(func() error { return g.SetPercentOpen(context.Background(), float64(i)/calls, nil) })
		prev = registered(t, &g.motion, prev)
	}
	release()

	shouldBeCanceled(t, awaitMove(t, held).err)
	for i := range calls - 1 {
		shouldBeCanceled(t, awaitMove(t, results[i]).err)
	}
	test.That(t, awaitMove(t, results[calls-1]).err, test.ShouldBeNil)
	test.That(t, bus.targets(), test.ShouldResemble, []int{fullyOpenPosition, 2 + int(math.Round(float64(calls-1)/calls*838))})
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperWaiterGivesUpWithoutReleasingSlotEarly(t *testing.T) {
	bus := newFakeGripperBus(t, 0, 5000)
	g := newTestGripper(t, bus, submodelG1)
	gated, release := bus.holdTargetWrites()

	a := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
	<-gated
	opA := registered(t, &g.motion, nil)
	ctxB, cancelB := context.WithCancel(context.Background())
	b := startMove(func() error { return g.SetPercentOpen(ctxB, 0, nil) })
	opB := registered(t, &g.motion, opA)
	cancelB()
	rb := awaitMove(t, b)
	shouldBeCanceled(t, rb.err)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)

	c := startMove(func() error { return g.SetPercentOpen(context.Background(), 0.5, nil) })
	registered(t, &g.motion, opB)
	release()

	shouldBeCanceled(t, awaitMove(t, a).err)
	test.That(t, awaitMove(t, c).err, test.ShouldBeNil)
	test.That(t, bus.targets(), test.ShouldResemble, []int{fullyOpenPosition, 421})
	waitFor(t, "IsMoving to clear", func() bool { return !isMoving(t, g) })
}

func TestGripperStopAfterSupersededWaiterWritesNothingStale(t *testing.T) {
	bus := newFakeGripperBus(t, 300, 5000)
	g := newTestGripper(t, bus, submodelG1)
	gated, release := bus.holdTargetWrites()

	a := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
	<-gated
	opA := registered(t, &g.motion, nil)
	b := startMove(func() error { return g.SetPercentOpen(context.Background(), 0, nil) })
	registered(t, &g.motion, opA)
	stopped := make(chan error, 1)
	go func() { stopped <- g.Stop(context.Background(), nil) }()
	waitFor(t, "Stop to supersede B", func() bool {
		select {
		case r := <-b:
			shouldBeCanceled(t, r.err)
			return true
		default:
			return false
		}
	})
	release()
	shouldBeCanceled(t, awaitMove(t, a).err)
	test.That(t, <-stopped, test.ShouldBeNil)
	targets := bus.targets()
	test.That(t, targets, test.ShouldHaveLength, 2)
	test.That(t, targets[0], test.ShouldEqual, fullyOpenPosition)
	test.That(t, targets[1], test.ShouldBeGreaterThanOrEqualTo, 300)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func writeAddrs(writes []gripperWrite) []uint16 {
	out := make([]uint16, len(writes))
	for i, w := range writes {
		out[i] = w.addr
	}
	return out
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
	bus := newFakeGripperBus(t, 300, 5000)
	g := newTestGripper(t, bus, submodelG2)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)
	x.gripperSpeed.Store(1234) // as if gripper_speed or set_gripper_speed had written Fn303

	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeTrue)

	n := bus.writeCount()
	test.That(t, g.SetPercentOpen(ctx, 0.5, nil), test.ShouldBeNil)
	test.That(t, bus.writesFrom(n), test.ShouldResemble, append(positionSetupAfterForce(1234), posWrite(420)))
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeFalse)

	n = bus.writeCount()
	test.That(t, g.SetPercentOpen(ctx, 0.6, nil), test.ShouldBeNil)
	test.That(t, bus.writesFrom(n), test.ShouldResemble, []gripperWrite{posWrite(504)})
}

func TestGripperG2SetPercentOpenThenGrabUsesForceBlock(t *testing.T) {
	ctx := context.Background()
	bus := newFakeGripperBus(t, 300, 5000)
	g := newTestGripper(t, bus, submodelG2)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)

	test.That(t, g.SetPercentOpen(ctx, 0.5, nil), test.ShouldBeNil)
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeFalse)

	n := bus.writeCount()
	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, bus.writesFrom(n), test.ShouldResemble, []gripperWrite{
		{addr: gripperControlModeReg, values: []uint16{0}},
		{addr: gripperControlModeReg, values: []uint16{1, g.speed, g.force, 0, 0}},
	})
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeTrue)
	test.That(t, bus.position(), test.ShouldEqual, 0)

	// And back: the next proportional move leaves force mode again before its target.
	n = bus.writeCount()
	test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
	writes := bus.writesFrom(n)
	test.That(t, writes[0], test.ShouldResemble, gripperWrite{addr: gripperControlModeReg, values: []uint16{0}})
	test.That(t, writes[len(writes)-1], test.ShouldResemble, posWrite(fullyOpenPosition))
}

// A streamed G2 SetPercentOpen must not touch the control mode per call: that is
// what restarted the grasp on every retarget and kept the jaws from moving.
func TestGripperG2SetPercentOpenStreamSetsUpOnce(t *testing.T) {
	const calls = 10
	ctx := context.Background()
	bus := newFakeGripperBus(t, 300, 2000)
	g := newTestGripper(t, bus, submodelG2)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)
	x.gripperSpeed.Store(1234)
	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)

	n := bus.writeCount()
	base := len(bus.targets())
	results := make([]<-chan moveResult, calls)
	for i := range calls {
		results[i] = startMove(func() error { return g.SetPercentOpen(ctx, 0.2+0.06*float64(i), nil) })
		waitForTargets(t, bus, base+i+1)
	}
	for i := range calls - 1 {
		shouldBeCanceled(t, awaitMove(t, results[i]).err)
	}
	test.That(t, awaitMove(t, results[calls-1]).err, test.ShouldBeNil)

	writes := bus.writesFrom(n)
	setup := positionSetupAfterForce(1234)
	test.That(t, writes[:len(setup)], test.ShouldResemble, setup)
	test.That(t, writes[len(setup):], test.ShouldHaveLength, calls)
	for _, w := range writes[len(setup):] {
		test.That(t, w.addr, test.ShouldEqual, gripperTargetPosReg)
	}
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestGripperG2StopDuringPositionMoveHoldsInPositionMode(t *testing.T) {
	ctx := context.Background()
	bus := newFakeGripperBus(t, 0, 200)
	g := newTestGripper(t, bus, submodelG2)
	x, err := g.bus()
	test.That(t, err, test.ShouldBeNil)

	set := startMove(func() error { return g.SetPercentOpen(ctx, 1, nil) })
	waitForTargets(t, bus, 1)
	waitFor(t, "jaws to travel", func() bool { return bus.position() > 20 })
	n := bus.writeCount()
	test.That(t, g.Stop(ctx, nil), test.ShouldBeNil)
	shouldBeCanceled(t, awaitMove(t, set).err)

	// The hold lands after the cancelled move's target and stays in position mode.
	writes := bus.writesFrom(n)
	test.That(t, writeAddrs(writes), test.ShouldResemble, []uint16{gripperEnableReg, gripperModeReg, gripperTargetPosReg})
	targets := bus.targets()
	test.That(t, targets, test.ShouldHaveLength, 2)
	test.That(t, targets[1], test.ShouldBeLessThan, fullyOpenPosition/2)
	test.That(t, x.gripperControlMode.Load(), test.ShouldBeFalse)
	waitFor(t, "jaws to settle at the hold", func() bool { return !isMoving(t, g) })

	// So the next proportional move needs no setup.
	n = bus.writeCount()
	test.That(t, g.SetPercentOpen(ctx, 0.5, nil), test.ShouldBeNil)
	test.That(t, bus.writesFrom(n), test.ShouldResemble, []gripperWrite{posWrite(420)})
}
