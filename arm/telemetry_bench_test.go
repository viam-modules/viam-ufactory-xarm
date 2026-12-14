package arm

import (
	"fmt"
	"math"
	"os"
	"path/filepath"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
)

func benchSample(i int) realtimeSample {
	s := realtimeSample{ControllerUS: uint64(i) * 4000, HostRecv: time.Now(), State: 1, Mode: 1}
	for j := range realtimeJoints {
		v := float32(math.Sin(float64(i+j) / 100))
		s.TargetPos[j], s.TargetVel[j], s.TargetAcc[j] = v, v/3, v/7
		s.ActualPos[j], s.ActualVel[j], s.ActualAcc[j] = v+0.001, v/3+0.002, v/7+0.003
		s.Current[j], s.Torque[j] = v*2, v*5
	}
	return s
}

// BenchmarkMoveLoggerRoute is the per-sample cost of routing a sample to a
// running move, which the logger pays 250 times a second.
func BenchmarkMoveLoggerRoute(b *testing.B) {
	l := newMoveLogger(moveLoggerConfig{dir: b.TempDir()}, nil, func() uint64 { return 0 }, logging.NewTestLogger(b))
	l.lastSample.Store(time.Now().UnixNano())
	r := l.begin(moveInfo{kind: moveKindUnary, dof: 6})
	smp := benchSample(1)
	b.ReportAllocs()
	b.ResetTimer()
	for i := range b.N {
		// Start a new five-minute move's worth of samples now and then, so
		// slice growth is counted and memory stays bounded.
		if i%(5*60*250) == 0 {
			r.samples = nil
		}
		l.route(smp)
	}
}

// BenchmarkTelemetryWrite is the cost of encoding and writing one move's file.
func BenchmarkTelemetryWrite(b *testing.B) {
	for _, secs := range []int{1, 10, 60, 300} {
		b.Run(fmt.Sprintf("%ds", secs), func(b *testing.B) {
			dir := b.TempDir()
			l := newMoveLogger(moveLoggerConfig{dir: dir, resourceName: "arm", armModel: "xArm6"}, nil,
				func() uint64 { return 0 }, logging.NewTestLogger(b))
			nSteps, nSamples := secs*100, secs*250
			info := moveInfo{kind: moveKindUnary, planner: plannerRaw, dof: 6, moveHZ: 100, speed: 1, acceleration: 2}
			start := time.Now()
			r := &moveRecord{l: l, id: "bench", info: info, start: start, end: start.Add(time.Duration(secs) * time.Second)}
			for i := range nSteps {
				p := make([]float64, 6)
				for j := range p {
					p[j] = math.Sin(float64(i+j) / 100)
				}
				r.info.steps = append(r.info.steps, p)
				due := start.Add(time.Duration(i) * 10 * time.Millisecond)
				r.sends = append(r.sends, sendRecord{step: i, intended: due, sent: due.Add(437 * time.Microsecond)})
			}
			r.info.waypoints = r.info.steps[len(r.info.steps)-1:]
			for i := range nSamples {
				s := benchSample(i)
				s.HostRecv = start.Add(time.Duration(i) * 4 * time.Millisecond)
				r.samples = append(r.samples, s)
			}
			b.ReportAllocs()
			b.ResetTimer()
			for range b.N {
				if err := l.writeFile(r); err != nil {
					b.Fatal(err)
				}
			}
			b.StopTimer()
			fi, err := os.Stat(filepath.Join(dir, l.telemetryFileName(r)))
			if err != nil {
				b.Fatal(err)
			}
			b.ReportMetric(float64(fi.Size())/1e6, "MB/file")
		})
	}
}
