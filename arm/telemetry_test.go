package arm

import (
	"context"
	"encoding/json"
	"errors"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

// newTestMoveLogger returns an unstarted logger fed from the returned channel
// instead of a real-time connection.
func newTestMoveLogger(t *testing.T, cfg moveLoggerConfig) (*moveLogger, chan rtSample) {
	t.Helper()
	if cfg.dir == "" {
		cfg.dir = t.TempDir()
	}
	cfg.resourceName, cfg.armModel = "arm", "xArm6"
	ch := make(chan rtSample, 64)
	l := newMoveLogger(cfg, ch, func() uint64 { return 0 }, logging.NewTestLogger(t))
	return l, ch
}

// startTestMoveLogger returns a running logger that has taken a sample, so
// moves begun on it are recorded.
func startTestMoveLogger(t *testing.T, cfg moveLoggerConfig) (*moveLogger, chan rtSample) {
	t.Helper()
	l, ch := newTestMoveLogger(t, cfg)
	l.start()
	t.Cleanup(l.close)
	sendRT(t, ch, rtSample{})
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

// sendRT hands samples to the logger and waits until it has routed them. The
// logger routes one sample before taking the next, so once it has taken a
// final barrier sample, every sample before it is routed. The barrier's zero
// HostRecv predates every move, so the logger drops it.
func sendRT(t *testing.T, ch chan rtSample, samples ...rtSample) {
	t.Helper()
	for _, s := range samples {
		ch <- s
	}
	ch <- rtSample{}
	deadline := time.Now().Add(2 * time.Second)
	for len(ch) > 0 {
		if time.Now().After(deadline) {
			t.Fatal("logger did not read its samples")
		}
		time.Sleep(time.Millisecond)
	}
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
		kind: moveKindUnary, planner: "raw", dof: 6, moveHZ: 100,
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
		later := rtAt(5000)
		later.HostRecv = start.Add(5 * time.Millisecond)
		sendRT(t, ch, rtAt(1000), later)
		r.finish(nil)
		sendRT(t, ch, rtAt(9000)) // after the move finished, so not kept

		names := waitForTelemetryFiles(t, dir, 1)
		test.That(t, names[0], test.ShouldEqual, r.id+"_arm_realtime_trajectory.json")
		f := readTelemetry(t, filepath.Join(dir, names[0]))

		test.That(t, f.MoveID, test.ShouldEqual, r.id)
		test.That(t, f.RobotModel, test.ShouldEqual, "xArm6")
		test.That(t, f.ResourceName, test.ShouldEqual, "arm")
		test.That(t, f.Kind, test.ShouldEqual, moveKindUnary)
		test.That(t, f.Planner, test.ShouldEqual, "raw")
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

		test.That(t, len(f.RealtimeSamples), test.ShouldEqual, 2)
		s := f.RealtimeSamples[1]
		test.That(t, s.TimestampUS, test.ShouldEqual, 5000)
		test.That(t, s.HostRecvUS, test.ShouldEqual, 5000)
		test.That(t, s.Positions, test.ShouldResemble, []float32{0, 1, 2, 3, 4, 5})
		test.That(t, s.TargetPositions[5], test.ShouldEqual, 5.5)
	})

	t.Run("a streamed move records arrival times and no limits", func(t *testing.T) {
		dir := t.TempDir()
		l, _ := startTestMoveLogger(t, moveLoggerConfig{dir: dir})

		r := l.begin(moveInfo{kind: moveKindStreamed, planner: "caller", dof: 6})
		received := time.Now()
		test.That(t, r.addPoint([]float64{0, 0, 0, 0, 0, 0}, 0), test.ShouldEqual, 0)
		step := r.addPoint([]float64{1, 1, 1, 1, 1, 1}, 10*time.Millisecond)
		test.That(t, step, test.ShouldEqual, 1)
		r.recordSend(sendRecord{step: step, received: received, intended: received, sent: received})
		r.finish(nil)
		l.close()

		f := readTelemetry(t, filepath.Join(dir, telemetryFiles(t, dir)[0]))
		test.That(t, f.Kind, test.ShouldEqual, moveKindStreamed)
		test.That(t, f.Planner, test.ShouldEqual, "caller")
		test.That(t, f.Configuration, test.ShouldBeNil)
		test.That(t, len(f.PlannedTrajectory), test.ShouldEqual, 2)
		test.That(t, f.PlannedTrajectory[1].TimeFromStart, test.ShouldAlmostEqual, 0.01)
		test.That(t, len(f.Sends), test.ShouldEqual, 1)
		test.That(t, f.Sends[0].ReceivedUS, test.ShouldNotBeNil)
	})

	t.Run("records the move's error", func(t *testing.T) {
		dir := t.TempDir()
		l, _ := startTestMoveLogger(t, moveLoggerConfig{dir: dir})
		l.begin(unaryInfo()).finish(errors.New("servo error"))
		l.close()
		f := readTelemetry(t, filepath.Join(dir, telemetryFiles(t, dir)[0]))
		test.That(t, f.Error, test.ShouldEqual, "servo error")
	})

	t.Run("a sample from after the move finished writes it", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := startTestMoveLogger(t, moveLoggerConfig{dir: dir})

		r := l.begin(unaryInfo())
		sendRT(t, ch, rtAt(1000))
		r.finish(nil)
		sendRT(t, ch, rtAt(2000))

		f := readTelemetry(t, filepath.Join(dir, waitForTelemetryFiles(t, dir, 1)[0]))
		test.That(t, len(f.RealtimeSamples), test.ShouldEqual, 1)
		test.That(t, f.RealtimeSamples[0].TimestampUS, test.ShouldEqual, 1000)
	})

	t.Run("the next move writes the previous one", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := startTestMoveLogger(t, moveLoggerConfig{dir: dir})

		first := l.begin(unaryInfo())
		sendRT(t, ch, rtAt(1000))
		first.finish(nil)
		second := l.begin(unaryInfo())
		sendRT(t, ch, rtAt(3000))
		waitForTelemetryFiles(t, dir, 1)
		second.finish(nil)
		l.close()

		got := map[string][]uint64{}
		for _, name := range telemetryFiles(t, dir) {
			f := readTelemetry(t, filepath.Join(dir, name))
			for _, smp := range f.RealtimeSamples {
				got[f.MoveID] = append(got[f.MoveID], smp.TimestampUS)
			}
		}
		test.That(t, got, test.ShouldResemble, map[string][]uint64{first.id: {1000}, second.id: {3000}})
	})

	t.Run("a slow write holds up neither samples nor the next move", func(t *testing.T) {
		l, ch := newTestMoveLogger(t, moveLoggerConfig{})
		started, release := make(chan struct{}, 2), make(chan struct{})
		var mu sync.Mutex
		var written []*moveRecord
		l.write = func(r *moveRecord) error {
			started <- struct{}{}
			<-release
			mu.Lock()
			defer mu.Unlock()
			written = append(written, r)
			return nil
		}
		l.start()
		sendRT(t, ch, rtSample{})

		first := l.begin(unaryInfo())
		first.finish(nil)
		// A sample stamped after the first move finished gets it written.
		sendRT(t, ch, rtAt(0))
		<-started // the first write is stuck

		second := l.begin(unaryInfo())
		test.That(t, second, test.ShouldNotBeNil)
		sendRT(t, ch, rtAt(1000), rtAt(5000), rtAt(9000))
		l.mu.Lock()
		n := len(second.samples)
		l.mu.Unlock()
		test.That(t, n, test.ShouldEqual, 3)

		close(release)
		second.finish(nil)
		l.close()
		// close waited for the writes, so written is settled.
		mu.Lock()
		defer mu.Unlock()
		test.That(t, len(written), test.ShouldEqual, 2)
		test.That(t, written, test.ShouldContain, first)
		test.That(t, written, test.ShouldContain, second)
	})

	t.Run("close writes a finished move", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := newTestMoveLogger(t, moveLoggerConfig{dir: dir})
		l.start()
		sendRT(t, ch, rtSample{})

		l.begin(moveInfo{kind: moveKindDirect, dof: 6}).finish(nil)
		l.close()

		names := telemetryFiles(t, dir)
		test.That(t, len(names), test.ShouldEqual, 1)
		test.That(t, readTelemetry(t, filepath.Join(dir, names[0])).Kind, test.ShouldEqual, moveKindDirect)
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

	t.Run("skips moves while no samples arrive", func(t *testing.T) {
		dir := t.TempDir()
		l, ch := newTestMoveLogger(t, moveLoggerConfig{dir: dir})
		l.start()
		t.Cleanup(l.close)

		test.That(t, l.begin(unaryInfo()), test.ShouldBeNil)
		sendRT(t, ch, rtSample{})
		test.That(t, l.begin(unaryInfo()), test.ShouldNotBeNil)
		l.lastSample.Store(time.Now().Add(-reportStaleAfter - time.Second).UnixNano())
		test.That(t, l.begin(unaryInfo()), test.ShouldBeNil)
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
		l.start()
		sendRT(t, ch, rtSample{})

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
		// The first connection's one packet lets a move begin; the rest arrive
		// on the reconnect, half a second later, after the move has begun.
		srv := newFakeReportServer(t, pkts[:1], pkts[1:])
		logger := logging.NewTestLogger(t)
		rt := newRTStream(context.Background(), srv.ln.Addr().String(), telemetrySampleBuffer, logger)
		t.Cleanup(rt.close)
		l := newMoveLogger(moveLoggerConfig{
			dir: dir, resourceName: "arm", armModel: "xArm6",
		}, rt.samples(), rt.Drops, logger)
		l.start()
		t.Cleanup(l.close)

		deadline := time.Now().Add(3 * time.Second)
		r := l.begin(unaryInfo())
		for r == nil {
			if time.Now().After(deadline) {
				t.Fatal("no move began: the logger took no sample")
			}
			time.Sleep(5 * time.Millisecond)
			r = l.begin(unaryInfo())
		}
		want := len(pkts) - 1
		for {
			l.mu.Lock()
			n := len(r.samples)
			l.mu.Unlock()
			if n == want {
				break
			}
			if time.Now().After(deadline) {
				t.Fatalf("move collected %d samples, want %d", n, want)
			}
			time.Sleep(10 * time.Millisecond)
		}
		r.finish(nil)
		l.close()
		f := readTelemetry(t, filepath.Join(dir, telemetryFiles(t, dir)[0]))
		test.That(t, len(f.RealtimeSamples), test.ShouldEqual, want)
		test.That(t, f.RealtimeSamples[0].TimestampUS, test.ShouldEqual, 5000)
	})
}
