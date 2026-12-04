package arm

import (
	"context"
	"sync/atomic"
	"testing"
	"time"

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
