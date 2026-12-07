package arm

import (
	"context"
	"encoding/json"
	"errors"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

var testStatus = richReport{WarnCode: 2, BrakeMask: 0x3f, EnableMask: 0x3f}

// newTestMoveLogger returns an unstarted logger fed from the returned channel
// instead of a real-time connection, with a short tail window.
func newTestMoveLogger(t *testing.T, cfg moveLoggerConfig) (*moveLogger, chan rtSample) {
	t.Helper()
	if cfg.dir == "" {
		cfg.dir = t.TempDir()
	}
	cfg.resourceName, cfg.armModel = "arm", "xArm6"
	if cfg.status == nil {
		cfg.status = func() (richReport, error) { return testStatus, nil }
	}
	ch := make(chan rtSample, 64)
	l := newMoveLogger(cfg, ch, func() uint64 { return 0 }, logging.NewTestLogger(t))
	l.tailWindow = 200 * time.Millisecond
	return l, ch
}

func startTestMoveLogger(t *testing.T, cfg moveLoggerConfig) (*moveLogger, chan rtSample) {
	t.Helper()
	l, ch := newTestMoveLogger(t, cfg)
	l.start()
	t.Cleanup(l.close)
	return l, ch
}

func rtAt(us uint64) rtSample {
	s := rtSample{ControllerUS: us, HostRecv: time.Now(), State: 1, Mode: 1}
	for j := range rtJoints {
		s.ActualPos[j] = float32(j)
		s.TargetPos[j] = float32(j) + 0.5
	}
	return s
}

// sendRT hands samples to the logger and waits until it has routed them.
func sendRT(t *testing.T, l *moveLogger, ch chan rtSample, samples ...rtSample) {
	t.Helper()
	for _, s := range samples {
		ch <- s
	}
	deadline := time.Now().Add(2 * time.Second)
	for len(ch) > 0 {
		if time.Now().After(deadline) {
			t.Fatal("logger did not read its samples")
		}
		time.Sleep(time.Millisecond)
	}
	// The channel is empty once the last sample is taken, not once it is
	// routed; taking the lock waits out a route in progress.
	l.mu.Lock()
	//nolint:staticcheck // an empty critical section is the point: it waits for route to release the lock
	l.mu.Unlock()
}

func telemetryFiles(t *testing.T, dir string) []string {
	t.Helper()
	entries, err := os.ReadDir(dir)
	test.That(t, err, test.ShouldBeNil)
	var names []string
	for _, e := range entries {
		if strings.HasSuffix(e.Name(), ".json") && !strings.HasPrefix(e.Name(), ".") {
			names = append(names, e.Name())
		}
	}
	slices.Sort(names)
	return names
}

func waitForTelemetryFiles(t *testing.T, dir string, n int) []string {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for {
		names := telemetryFiles(t, dir)
		if len(names) >= n {
			return names
		}
		if time.Now().After(deadline) {
			t.Fatalf("found %d telemetry files, want %d: %v", len(names), n, names)
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func readTelemetry(t *testing.T, path string) telemetryFile {
	t.Helper()
	data, err := os.ReadFile(path)
	test.That(t, err, test.ShouldBeNil)
	var f telemetryFile
	test.That(t, json.Unmarshal(data, &f), test.ShouldBeNil)
	return f
}

func unaryInfo() moveInfo {
	return moveInfo{
		kind: moveKindUnary, mode: "servo", planner: "raw", dof: 6, moveHZ: 100,
		speed: 1, acceleration: 2,
		waypoints: [][]float64{{1, 1, 1, 1, 1, 1}},
		steps:     [][]float64{{0, 0, 0, 0, 0, 0}, {0.5, 0.5, 0.5, 0.5, 0.5, 0.5}, {1, 1, 1, 1, 1, 1}},
	}
}

func TestMoveLogger(t *testing.T) {
	t.Run("writes a unary move", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := startTestMoveLogger(t, moveLoggerConfig{dir: dir})

		info := unaryInfo()
		r := l.begin(info)
		info.steps[0][0] = 99 // the caller may reuse its slices once the move returns
		start := r.start
		for i := range 3 {
			intended := start.Add(time.Duration(i) * 10 * time.Millisecond)
			r.recordSend(sendRecord{step: i, intended: intended, sent: intended.Add(2 * time.Millisecond)})
		}
		sendRT(t, l, ch, rtAt(1000), rtAt(5000))
		r.finish(nil)
		late := rtAt(9000)
		sendRT(t, l, ch, late)
		late.HostRecv = time.Now().Add(time.Hour) // after the tail window closes
		sendRT(t, l, ch, late)

		names := waitForTelemetryFiles(t, dir, 1)
		test.That(t, names[0], test.ShouldEndWith, "_arm_unary.json")
		f := readTelemetry(t, filepath.Join(dir, names[0]))

		test.That(t, f.SchemaVersion, test.ShouldEqual, telemetrySchemaVersion)
		test.That(t, f.MoveID, test.ShouldNotBeEmpty)
		test.That(t, f.RobotModel, test.ShouldEqual, "xArm6")
		test.That(t, f.ResourceName, test.ShouldEqual, "arm")
		test.That(t, f.Kind, test.ShouldEqual, moveKindUnary)
		test.That(t, f.IntendedMode, test.ShouldEqual, "servo")
		test.That(t, f.Planner, test.ShouldEqual, "raw")
		test.That(t, f.MoveHZ, test.ShouldEqual, 100)
		test.That(t, f.Outcome, test.ShouldEqual, "ok")
		test.That(t, f.Error, test.ShouldBeEmpty)
		test.That(t, f.Configuration, test.ShouldNotBeNil)
		test.That(t, f.Configuration.MaxVelocity, test.ShouldResemble, []float64{1, 1, 1, 1, 1, 1})
		test.That(t, f.Configuration.MaxAcceleration, test.ShouldResemble, []float64{2, 2, 2, 2, 2, 2})
		test.That(t, f.Waypoints, test.ShouldResemble, [][]float64{{1, 1, 1, 1, 1, 1}})

		test.That(t, len(f.PlannedTrajectory), test.ShouldEqual, 3)
		test.That(t, f.PlannedTrajectory[0].Positions[0], test.ShouldEqual, 0)
		test.That(t, f.PlannedTrajectory[2].TimeFromStart, test.ShouldAlmostEqual, 0.02)

		test.That(t, len(f.Sends), test.ShouldEqual, 3)
		test.That(t, f.Sends[2].Step, test.ShouldEqual, 2)
		test.That(t, f.Sends[2].IntendedUS, test.ShouldEqual, 20000)
		test.That(t, f.Sends[2].SentUS, test.ShouldEqual, 22000)
		test.That(t, f.Sends[2].ReceivedUS, test.ShouldBeNil)

		test.That(t, len(f.RealtimeSamples), test.ShouldEqual, 3)
		s := f.RealtimeSamples[2]
		test.That(t, s.TimestampUS, test.ShouldEqual, 9000)
		test.That(t, s.HostRecvUS, test.ShouldBeGreaterThan, 0)
		test.That(t, s.Positions, test.ShouldResemble, []float32{0, 1, 2, 3, 4, 5})
		test.That(t, s.TargetPositions[5], test.ShouldEqual, 5.5)
		test.That(t, *s.WarnCode, test.ShouldEqual, 2)
		test.That(t, *s.ErrorCode, test.ShouldEqual, 0)
		test.That(t, *s.BrakeMask, test.ShouldEqual, 0x3f)
	})

	t.Run("a streamed move records arrival times and no limits", func(t *testing.T) {
		dir := t.TempDir()
		l, _ := startTestMoveLogger(t, moveLoggerConfig{dir: dir})

		r := l.begin(moveInfo{kind: moveKindStreamed, mode: "servo", planner: "caller", dof: 6})
		received := time.Now()
		test.That(t, r.addPoint([]float64{0, 0, 0, 0, 0, 0}, 0), test.ShouldEqual, 0)
		step := r.addPoint([]float64{1, 1, 1, 1, 1, 1}, 10*time.Millisecond)
		test.That(t, step, test.ShouldEqual, 1)
		r.recordSend(sendRecord{step: step, received: received, intended: received, sent: received})
		r.finish(nil)

		f := readTelemetry(t, filepath.Join(dir, waitForTelemetryFiles(t, dir, 1)[0]))
		test.That(t, f.Kind, test.ShouldEqual, moveKindStreamed)
		test.That(t, f.Planner, test.ShouldEqual, "caller")
		test.That(t, f.Configuration, test.ShouldBeNil)
		test.That(t, f.MoveHZ, test.ShouldEqual, 0)
		test.That(t, len(f.PlannedTrajectory), test.ShouldEqual, 2)
		test.That(t, f.PlannedTrajectory[1].TimeFromStart, test.ShouldAlmostEqual, 0.01)
		test.That(t, len(f.Sends), test.ShouldEqual, 1)
		test.That(t, f.Sends[0].ReceivedUS, test.ShouldNotBeNil)
	})

	t.Run("outcome", func(t *testing.T) {
		for _, c := range []struct {
			err     error
			outcome string
		}{
			{context.Canceled, "cancelled"},
			{errors.New("servo error"), "error"},
		} {
			dir := t.TempDir()
			l, _ := startTestMoveLogger(t, moveLoggerConfig{dir: dir})
			l.begin(unaryInfo()).finish(c.err)
			f := readTelemetry(t, filepath.Join(dir, waitForTelemetryFiles(t, dir, 1)[0]))
			test.That(t, f.Outcome, test.ShouldEqual, c.outcome)
			test.That(t, f.Error, test.ShouldEqual, c.err.Error())
		}
	})

	t.Run("the next move ends the previous move's tail", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := newTestMoveLogger(t, moveLoggerConfig{dir: dir})
		l.tailWindow = time.Hour
		l.start()
		t.Cleanup(l.close)

		first := l.begin(unaryInfo())
		sendRT(t, l, ch, rtAt(1000))
		first.finish(nil)
		sendRT(t, l, ch, rtAt(2000))
		second := l.begin(unaryInfo())
		sendRT(t, l, ch, rtAt(3000))
		// The first move is written without waiting out its hour-long tail.
		waitForTelemetryFiles(t, dir, 1)
		second.finish(nil)
		l.close()

		var got [][]uint64
		for _, name := range telemetryFiles(t, dir) {
			var us []uint64
			for _, smp := range readTelemetry(t, filepath.Join(dir, name)).RealtimeSamples {
				us = append(us, smp.TimestampUS)
			}
			got = append(got, us)
		}
		test.That(t, got, test.ShouldResemble, [][]uint64{{1000, 2000}, {3000}})
	})

	t.Run("status fields are absent without a fresh rich report", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := startTestMoveLogger(t, moveLoggerConfig{
			dir:    dir,
			status: func() (richReport, error) { return richReport{}, errNoReport },
		})
		r := l.begin(unaryInfo())
		sendRT(t, l, ch, rtAt(1000))
		r.finish(nil)

		f := readTelemetry(t, filepath.Join(dir, waitForTelemetryFiles(t, dir, 1)[0]))
		test.That(t, f.RealtimeSamples[0].ErrorCode, test.ShouldBeNil)
		test.That(t, f.RealtimeSamples[0].WarnCode, test.ShouldBeNil)
	})

	t.Run("a slow write holds samples and loses no move", func(t *testing.T) {
		l, ch := newTestMoveLogger(t, moveLoggerConfig{})
		started, release := make(chan struct{}, 3), make(chan struct{})
		var written []*moveRecord
		l.write = func(r *moveRecord) error {
			started <- struct{}{}
			<-release
			written = append(written, r)
			return nil
		}
		l.start()

		first := l.begin(unaryInfo())
		first.finish(nil)
		<-started // the first write is stuck
		// The logger is busy writing, so samples wait in the channel for it,
		// including these that arrived before the next move began.
		for i := range 5 {
			early := rtAt(uint64(100 * (i + 1)))
			early.HostRecv = early.HostRecv.Add(-time.Second)
			ch <- early
		}
		second := l.begin(unaryInfo())
		for i := range 10 {
			ch <- rtAt(uint64(1000 + 4000*i))
		}
		close(release)

		deadline := time.Now().Add(2 * time.Second)
		for {
			l.mu.Lock()
			n := len(second.samples)
			var firstUS uint64
			if n > 0 {
				firstUS = second.samples[0].rt.ControllerUS
			}
			l.mu.Unlock()
			if n >= 10 {
				test.That(t, n, test.ShouldEqual, 10)
				test.That(t, firstUS, test.ShouldEqual, 1000)
				break
			}
			if time.Now().After(deadline) {
				t.Fatalf("second move collected %d samples, want 10", n)
			}
			time.Sleep(5 * time.Millisecond)
		}
		second.finish(nil)
		l.close()
		// close waited for run to exit, so written is settled.
		test.That(t, written, test.ShouldResemble, []*moveRecord{first, second})
	})

	t.Run("close writes an ended move without waiting out its tail", func(t *testing.T) {
		dir := t.TempDir()
		l, _ := newTestMoveLogger(t, moveLoggerConfig{dir: dir})
		l.tailWindow = time.Hour
		l.start()

		l.begin(moveInfo{kind: moveKindDirect, mode: moveModePosition, dof: 6}).finish(nil)
		l.close()

		names := telemetryFiles(t, dir)
		test.That(t, len(names), test.ShouldEqual, 1)
		test.That(t, names[0], test.ShouldEndWith, "_arm_direct.json")
		test.That(t, l.begin(unaryInfo()), test.ShouldBeNil)
	})

	t.Run("a move still running at close is not written", func(t *testing.T) {
		dir := t.TempDir()
		l, _ := startTestMoveLogger(t, moveLoggerConfig{dir: dir})
		running := l.begin(unaryInfo())
		l.close()
		running.finish(nil)
		test.That(t, telemetryFiles(t, dir), test.ShouldBeEmpty)
	})

	t.Run("a move that begins while another runs replaces it", func(t *testing.T) {
		dir := t.TempDir()
		l, _ := startTestMoveLogger(t, moveLoggerConfig{dir: dir})
		replaced := l.begin(unaryInfo())
		next := l.begin(moveInfo{kind: moveKindDirect, mode: moveModePosition, dof: 6})
		replaced.finish(nil)
		next.finish(nil)
		l.close()

		names := telemetryFiles(t, dir)
		test.That(t, len(names), test.ShouldEqual, 1)
		test.That(t, names[0], test.ShouldEndWith, "_arm_direct.json")
	})

	t.Run("nil logger and record", func(t *testing.T) {
		var l *moveLogger
		r := l.begin(unaryInfo())
		test.That(t, r, test.ShouldBeNil)
		r.recordSend(sendRecord{})
		test.That(t, r.addPoint([]float64{0}, 0), test.ShouldEqual, 0)
		r.finish(nil)
		l.close()
	})

	t.Run("stops when its source closes", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := newTestMoveLogger(t, moveLoggerConfig{dir: dir})
		l.tailWindow = time.Hour
		l.start()

		l.begin(unaryInfo()).finish(nil)
		close(ch)
		select {
		case <-l.runDone:
		case <-time.After(2 * time.Second):
			t.Fatal("the logger kept running after its source closed")
		}
		l.close()
		test.That(t, len(telemetryFiles(t, dir)), test.ShouldEqual, 1)
	})

	t.Run("needs an output directory", func(t *testing.T) {
		test.That(t, prepareTelemetryDir(""), test.ShouldNotBeNil)
		dir := filepath.Join(t.TempDir(), "a", "b")
		test.That(t, prepareTelemetryDir(dir), test.ShouldBeNil)
		_, err := os.Stat(dir)
		test.That(t, err, test.ShouldBeNil)
	})

	t.Run("reads the real-time port", func(t *testing.T) {
		dir := t.TempDir()
		pkts, _ := rtPackets(20)
		// The first connection closes at once, so the packets arrive on the
		// reconnect, after the move has begun.
		srv := newFakeReportServer(t, nil, pkts)
		logger := logging.NewTestLogger(t)
		rt := newRTStream(context.Background(), srv.ln.Addr().String(), telemetrySampleBuffer, logger)
		t.Cleanup(rt.close)
		l := newMoveLogger(moveLoggerConfig{
			dir: dir, resourceName: "arm", armModel: "xArm6",
			status: func() (richReport, error) { return testStatus, nil },
		}, rt.samples(), rt.Drops, logger)
		l.start()
		t.Cleanup(l.close)

		r := l.begin(unaryInfo())
		deadline := time.Now().Add(3 * time.Second)
		for {
			l.mu.Lock()
			n := len(r.samples)
			l.mu.Unlock()
			if n == len(pkts) {
				break
			}
			if time.Now().After(deadline) {
				t.Fatalf("move collected %d samples, want %d", n, len(pkts))
			}
			time.Sleep(10 * time.Millisecond)
		}
		r.finish(nil)
		f := readTelemetry(t, filepath.Join(dir, waitForTelemetryFiles(t, dir, 1)[0]))
		test.That(t, len(f.RealtimeSamples), test.ShouldEqual, len(pkts))
		test.That(t, f.RealtimeSamples[0].TimestampUS, test.ShouldEqual, 1000)
	})
}
