package arm

import (
	"context"
	"fmt"
	"math"
	"runtime"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/test"
)

func TestResolveGripperConnectionType(t *testing.T) {
	logger := logging.NewTestLogger(t)

	// Explicit override wins over detection.
	test.That(t, resolveGripperConnectionType("contact", submodelV1, VacuumGripperModel, logger),
		test.ShouldEqual, connectionContact)
	test.That(t, resolveGripperConnectionType("plugin", submodelV2, VacuumGripperModel, logger),
		test.ShouldEqual, connectionPlugin)

	// Auto-detect from submodel.
	test.That(t, resolveGripperConnectionType("", submodelV2, VacuumGripperModel, logger),
		test.ShouldEqual, connectionContact)
	test.That(t, resolveGripperConnectionType("", submodelV1, VacuumGripperModel, logger),
		test.ShouldEqual, connectionPlugin)

	// Lite always uses plug-in, even if a connection_type is set.
	test.That(t, resolveGripperConnectionType("contact", submodelLite, VacuumGripperModelLite, logger),
		test.ShouldEqual, connectionPlugin)

	// Lite auto-detect (empty config) also stays plug-in.
	test.That(t, resolveGripperConnectionType("", submodelLite, VacuumGripperModelLite, logger),
		test.ShouldEqual, connectionPlugin)
}

func newTestVacuumGripper(t *testing.T, sealTimeoutMS int) (*myVacuumGripper, *recordingArm) {
	t.Helper()
	a := &recordingArm{}
	return &myVacuumGripper{
		arm:      a,
		conf:     &GripperConfig{VacuumSealTimeoutMS: sealTimeoutMS},
		opMgr:    operation.NewSingleOperationManager(),
		connType: connectionPlugin,
		logger:   logging.NewTestLogger(t),
	}, a
}

func TestVacuumGripperPercentOpenMatchesGrabAndOpen(t *testing.T) {
	ctx := context.Background()
	grabbed, grabArm := newTestVacuumGripper(t, 0)
	_, err := grabbed.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	opened, openArm := newTestVacuumGripper(t, 0)
	test.That(t, opened.Open(ctx, nil), test.ShouldBeNil)

	for _, tc := range []struct {
		percent float64
		want    []map[string]any
	}{
		{0, grabArm.commands()},
		{0.49, grabArm.commands()},
		{0.5, openArm.commands()},
		{1, openArm.commands()},
	} {
		g, a := newTestVacuumGripper(t, 0)
		test.That(t, g.SetPercentOpen(ctx, tc.percent, nil), test.ShouldBeNil)
		test.That(t, a.commands(), test.ShouldResemble, tc.want)
	}
}

func TestVacuumGripperPercentOpenReadback(t *testing.T) {
	ctx := context.Background()
	g, a := newTestVacuumGripper(t, 0)
	a.setSealed(true)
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
}

func TestVacuumGripperSetPercentOpenRange(t *testing.T) {
	g, a := newTestVacuumGripper(t, 0)
	for _, p := range []float64{math.NaN(), -0.01, 1.01} {
		test.That(t, g.SetPercentOpen(context.Background(), p, nil), test.ShouldNotBeNil)
	}
	test.That(t, a.commands(), test.ShouldBeEmpty)
}

func TestVacuumGripperSupersede(t *testing.T) {
	g, a := newTestVacuumGripper(t, 5000)
	grab := startMove(func() error { return g.SetPercentOpen(context.Background(), 0, nil) })
	waitFor(t, "suction on", func() bool { return len(a.actions()) == 1 })
	test.That(t, isMovingAny(t, g), test.ShouldBeTrue)

	release := startMove(func() error { return g.SetPercentOpen(context.Background(), 1, nil) })
	r := awaitMove(t, grab)
	shouldBeCanceled(t, r.err)
	test.That(t, r.elapsed, test.ShouldBeLessThan, time.Second)
	test.That(t, awaitMove(t, release).err, test.ShouldBeNil)
	test.That(t, a.actions(), test.ShouldResemble, []string{grabVacuumKey, openVacuumKey})
	test.That(t, isMovingAny(t, g), test.ShouldBeFalse)
}

func TestVacuumGripperContextCancelAndStop(t *testing.T) {
	for _, viaStop := range []bool{false, true} {
		t.Run(fmt.Sprintf("stop=%v", viaStop), func(t *testing.T) {
			g, a := newTestVacuumGripper(t, 5000)
			ctx, cancel := context.WithCancel(context.Background())
			defer cancel()
			grab := startMove(func() error { return g.SetPercentOpen(ctx, 0, nil) })
			waitFor(t, "suction on", func() bool { return len(a.actions()) == 1 })
			test.That(t, isMovingAny(t, g), test.ShouldBeTrue)
			if viaStop {
				test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
			} else {
				cancel()
			}
			shouldBeCanceled(t, awaitMove(t, grab).err)
			test.That(t, a.actions(), test.ShouldResemble, []string{grabVacuumKey})
			got, err := g.PercentOpen(context.Background(), nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, got, test.ShouldEqual, 0.0)
			test.That(t, isMovingAny(t, g), test.ShouldBeFalse)
		})
	}
}

func TestVacuumGripperSetPercentOpenStreaming(t *testing.T) {
	const calls = 300
	g, a := newTestVacuumGripper(t, 5000)
	baseline := runtime.NumGoroutine()
	results := make([]<-chan moveResult, calls)
	for i := range calls {
		results[i] = startMove(func() error { return g.SetPercentOpen(context.Background(), 0.049*float64(i%10), nil) })
		waitFor(t, "suction write", func() bool { return len(a.actions()) == i+1 })
	}
	a.setSealed(true)
	for i := range calls - 1 {
		shouldBeCanceled(t, awaitMove(t, results[i]).err)
	}
	test.That(t, awaitMove(t, results[calls-1]).err, test.ShouldBeNil)
	for _, action := range a.actions() {
		test.That(t, action, test.ShouldEqual, grabVacuumKey)
	}
	test.That(t, isMovingAny(t, g), test.ShouldBeFalse)
	test.That(t, g.opMgr.OpRunning(), test.ShouldBeFalse)
	waitFor(t, "goroutines to exit", func() bool { return runtime.NumGoroutine() <= baseline })
}
