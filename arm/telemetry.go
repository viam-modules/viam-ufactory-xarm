package arm

import (
	"encoding/json"
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"slices"
	"sync"
	"sync/atomic"
	"time"

	"github.com/google/uuid"
	"go.viam.com/rdk/logging"
)

// Per-move telemetry: for every move the arm makes, one JSON file holding the
// plan, when each setpoint was due and when it was sent, and the controller's
// real-time joint data. The top-level and per-sample key names follow the UR module's
// realtime_trajectory files, so the same tools read both.
//
// Telemetry must never affect motion. The move goroutine only appends to
// slices it owns; samples are routed on the logger's own goroutine, and each
// file is written on a goroutine of its own.

// telemetrySampleBuffer is the real-time channel's capacity, about four
// seconds of samples, so routing can stall briefly without drops.
const telemetrySampleBuffer = 1024

type moveKind string

const (
	moveKindUnary    moveKind = "unary"
	moveKindDirect   moveKind = "direct"
	moveKindStreamed moveKind = "streamed"
)

// What timed a move's setpoints: the module's raw planner, the trajectory
// generator, nothing (setpoints sent as given), or the caller for streamed
// moves.
const (
	plannerRaw     = "raw"
	plannerTrajGen = "trajgen"
	plannerNone    = "none"
	plannerCaller  = "caller"
)

// moveInfo describes a move as it starts.
type moveInfo struct {
	kind    moveKind
	planner string // one of the planner constants
	dof     int
	moveHZ  float64 // setpoint rate for unary and direct moves; 0 for streamed moves

	// speed and acceleration are the per-joint limits, in rad/s and rad/s²,
	// the move was planned with. Zero means no limits shaped the move.
	speed, acceleration float64

	waypoints [][]float64 // the goal positions the caller asked for
	steps     [][]float64 // the setpoints, one per send
}

// sendRecord is when one setpoint was due and when it went out. received is
// zero except for streamed moves, where it is when the point's batch was
// taken off the channel.
type sendRecord struct {
	step                     int
	received, intended, sent time.Time
}

// moveRecord collects one move's telemetry. The move's goroutine owns info,
// planTimes and sends until finish hands the record to the logger; the
// remaining fields are guarded by the logger's mutex.
type moveRecord struct {
	l         *moveLogger
	info      moveInfo
	planTimes []time.Duration
	sends     []sendRecord

	start        time.Time
	end          time.Time // zero while the move runs
	err          error
	dropsAtStart uint64
	dropsAtEnd   uint64

	samples []rtSample
}

type moveLoggerConfig struct {
	dir          string
	resourceName string
	armModel     string
}

// moveLogger writes one telemetry file per move. It reads real-time samples
// for the life of the arm and collects them for one move at a time, from when
// it begins until it finishes. The arm's operation manager waits for a move's
// finish before the next move begins, so each sample belongs to at most one
// move.
type moveLogger struct {
	cfg    moveLoggerConfig
	logger logging.Logger

	src   <-chan rtSample
	drops func() uint64
	// write persists a finished record; a field so tests can stall it.
	write func(*moveRecord) error
	// lastSample is when run last took a sample, in Unix nanoseconds. begin
	// reads it without the lock.
	lastSample atomic.Int64

	mu sync.Mutex
	// cur is the running move, or the last one until a sample stamped after it
	// finished arrives or the next move begins.
	cur *moveRecord
	// ended holds finished moves for run to write.
	ended  []*moveRecord
	closed bool

	stop     chan struct{}
	stopOnce sync.Once
	runDone  chan struct{} // closed when run returns
	writing  sync.WaitGroup
}

// prepareTelemetryDir creates the telemetry output directory. It fails when
// there is nowhere to write, so the caller can leave telemetry off without
// opening the real-time port.
func prepareTelemetryDir(dir string) error {
	if dir == "" {
		return errors.New("no telemetry_output_path set and VIAM_MODULE_DATA is empty")
	}
	if err := os.MkdirAll(dir, 0o750); err != nil {
		return fmt.Errorf("creating telemetry directory: %w", err)
	}
	return nil
}

// newMoveLogger returns an unstarted logger that reads samples from src, such
// as an rtStream's; drops reports how many samples the source has dropped. The
// logger does not own the source: whoever does closes it, before or after
// closing the logger.
func newMoveLogger(cfg moveLoggerConfig, src <-chan rtSample, drops func() uint64, logger logging.Logger) *moveLogger {
	l := &moveLogger{
		cfg:     cfg,
		logger:  logger,
		src:     src,
		drops:   drops,
		stop:    make(chan struct{}),
		runDone: make(chan struct{}),
	}
	l.write = l.writeFile
	return l
}

func (l *moveLogger) start() {
	go l.run()
}

// close stops reading samples, writes every move that has ended, and waits for
// the writes to finish. Safe to call on a nil logger and more than once.
func (l *moveLogger) close() {
	if l == nil {
		return
	}
	l.stopOnce.Do(func() { close(l.stop) })
	<-l.runDone
	l.writing.Wait()
}

// begin starts recording a move and returns its record, or nil when the
// logger is nil or closed, or no real-time sample has arrived for
// reportStaleAfter. Every moveRecord method is safe on nil, so motion code
// needs no checks.
func (l *moveLogger) begin(info moveInfo) *moveRecord {
	if l == nil {
		return nil
	}
	// Without samples a file would show only what was sent, not what the arm
	// did, and with no sample to close the move out it would wait in memory
	// until the logger closes.
	if time.Since(time.Unix(0, l.lastSample.Load())) > reportStaleAfter {
		return nil
	}
	info.waypoints = copyPositions(info.waypoints)
	info.steps = copyPositions(info.steps)
	r := &moveRecord{
		l:            l,
		info:         info,
		start:        time.Now(),
		sends:        make([]sendRecord, 0, len(info.steps)),
		dropsAtStart: l.drops(),
	}

	l.mu.Lock()
	defer l.mu.Unlock()
	if l.closed {
		return nil
	}
	if l.cur != nil {
		l.ended = append(l.ended, l.cur)
	}
	l.cur = r
	return r
}

// copyPositions copies the positions so the caller can reuse its slices while
// the record waits to be written.
func copyPositions(in [][]float64) [][]float64 {
	if len(in) == 0 {
		return nil
	}
	out := make([][]float64, len(in))
	for i, p := range in {
		out[i] = slices.Clone(p)
	}
	return out
}

// recordSend appends one send. It touches only the record, so the send loop
// never waits on the logger.
func (r *moveRecord) recordSend(s sendRecord) {
	if r == nil {
		return
	}
	r.sends = append(r.sends, s)
}

// addPoint appends a streamed point to the plan and returns its step index.
func (r *moveRecord) addPoint(positions []float64, t time.Duration) int {
	if r == nil {
		return 0
	}
	r.info.steps = append(r.info.steps, slices.Clone(positions))
	r.planTimes = append(r.planTimes, t)
	return len(r.info.steps) - 1
}

// finish ends the move with the error it returned, if any. The logger writes
// it once a sample stamped after now arrives, the next move begins, or the
// logger closes. Safe to call on a nil record.
func (r *moveRecord) finish(err error) {
	if r == nil {
		return
	}
	l := r.l
	now := time.Now()
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.cur != r {
		// The logger closed while this move ran.
		return
	}
	r.end, r.err = now, err
}

// run routes samples to the current move and starts writing each finished
// move's file.
func (l *moveLogger) run() {
	defer close(l.runDone)
	for {
		select {
		case smp, ok := <-l.src:
			if !ok {
				l.shutdown()
				return
			}
			l.route(smp)
		case <-l.stop:
			l.shutdown()
			return
		}
	}
}

func (l *moveLogger) route(smp rtSample) {
	l.lastSample.Store(time.Now().UnixNano())
	l.mu.Lock()
	if r := l.cur; r != nil {
		switch {
		case !r.end.IsZero() && !smp.HostRecv.Before(r.end):
			// Samples arrive in the order they were stamped, so every one from
			// before the move ended has been routed.
			l.ended = append(l.ended, r)
			l.cur = nil
		// A sample still in the channel when the current move began predates
		// it, and is dropped rather than given to a move that had not begun.
		case !smp.HostRecv.Before(r.start):
			r.samples = append(r.samples, smp)
		}
	}
	ready := l.ended
	l.ended = nil
	l.mu.Unlock()
	l.writeAll(ready)
}

// shutdown writes every move that has finished. A move still running is not
// written: its goroutine may still be appending sends, which writing must not
// read concurrently.
func (l *moveLogger) shutdown() {
	l.mu.Lock()
	l.closed = true
	pending := l.ended
	if r := l.cur; r != nil {
		if r.end.IsZero() {
			l.logger.Debugf("not writing telemetry for a move still running at close")
		} else {
			pending = append(pending, r)
		}
	}
	l.cur, l.ended = nil, nil
	l.mu.Unlock()
	l.writeAll(pending)
}

// writeAll writes records that the logger no longer holds, so nothing else
// reads them. Each is written on its own goroutine, so a slow disk never stops
// samples being routed.
func (l *moveLogger) writeAll(records []*moveRecord) {
	for _, r := range records {
		r.dropsAtEnd = l.drops()
		l.writing.Go(func() {
			if err := l.write(r); err != nil {
				l.logger.Warnf("writing move telemetry: %v", err)
			}
		})
	}
}

// telemetryFileName sorts by start time. Microseconds keep two moves that
// start in the same millisecond, such as a move that fails at once and its
// retry, apart.
func (l *moveLogger) telemetryFileName(r *moveRecord) string {
	return fmt.Sprintf("%016d_%s_%s.json", r.start.UnixMicro(), l.cfg.resourceName, r.info.kind)
}

func (l *moveLogger) writeFile(r *moveRecord) error {
	data, err := json.Marshal(l.encode(r))
	if err != nil {
		return err
	}
	name := l.telemetryFileName(r)
	// Write under a hidden name and rename, so a reader never sees a partial file.
	tmp := filepath.Join(l.cfg.dir, "."+name+".tmp")
	if err := os.WriteFile(tmp, data, 0o600); err != nil {
		return err
	}
	return os.Rename(tmp, filepath.Join(l.cfg.dir, name))
}

type telemetryFile struct {
	MoveID       string   `json:"move_id"`
	Timestamp    string   `json:"timestamp"`
	EndTimestamp string   `json:"end_timestamp"`
	RobotModel   string   `json:"robot_model"`
	ResourceName string   `json:"resource_name"`
	Kind         moveKind `json:"kind"`
	Planner      string   `json:"planner"`
	// Configuration holds the limits the move was planned with; it is absent
	// when no limits of ours shaped the move.
	Configuration *telemetryLimits `json:"configuration,omitempty"`
	Error         string           `json:"error,omitempty"`

	Waypoints         [][]float64   `json:"waypoints_rad,omitempty"`
	PlannedTrajectory []plannedJSON `json:"planned_trajectory"`
	Sends             []sendJSON    `json:"sends"`
	RealtimeSamples   []sampleJSON  `json:"realtime_samples"`

	RTDrops uint64 `json:"rt_drops"`
}

type telemetryLimits struct {
	MaxVelocity     []float64 `json:"max_velocity_rad_per_sec"`
	MaxAcceleration []float64 `json:"max_acceleration_rad_per_sec2"`
}

type plannedJSON struct {
	Positions     []float64 `json:"positions_rad"`
	TimeFromStart float64   `json:"time_from_start_sec"`
}

// sendJSON times are microseconds on the host's monotonic clock from the
// start of the move.
type sendJSON struct {
	Step       int    `json:"step"`
	ReceivedUS *int64 `json:"received_us,omitempty"`
	IntendedUS int64  `json:"intended_us"`
	SentUS     int64  `json:"sent_us"`
}

// sampleJSON is one real-time sample. timestamp_us is the controller's clock;
// host_recv_us is the host's monotonic clock from the start of the move.
type sampleJSON struct {
	TimestampUS         uint64    `json:"timestamp_us"`
	HostRecvUS          int64     `json:"host_recv_us"`
	State               byte      `json:"state"`
	Mode                byte      `json:"mode"`
	CmdNum              uint16    `json:"cmd_num"`
	Positions           []float32 `json:"positions_rad"`
	Velocities          []float32 `json:"velocities_rad_per_sec"`
	Accelerations       []float32 `json:"accelerations_rad_per_sec2"`
	TargetPositions     []float32 `json:"target_positions_rad"`
	TargetVelocities    []float32 `json:"target_velocities_rad_per_sec"`
	TargetAccelerations []float32 `json:"target_accelerations_rad_per_sec2"`
	ActualCurrent       []float32 `json:"actual_current"`
	EstimatedTorque     []float32 `json:"estimated_torque"`
}

func (l *moveLogger) encode(r *moveRecord) telemetryFile {
	f := telemetryFile{
		MoveID:            uuid.NewString(),
		Timestamp:         r.start.UTC().Format(time.RFC3339Nano),
		EndTimestamp:      r.end.UTC().Format(time.RFC3339Nano),
		RobotModel:        l.cfg.armModel,
		ResourceName:      l.cfg.resourceName,
		Kind:              r.info.kind,
		Planner:           r.info.planner,
		Waypoints:         r.info.waypoints,
		PlannedTrajectory: make([]plannedJSON, len(r.info.steps)),
		Sends:             make([]sendJSON, len(r.sends)),
		RealtimeSamples:   make([]sampleJSON, len(r.samples)),
		RTDrops:           r.dropsAtEnd - r.dropsAtStart,
	}
	if r.err != nil {
		f.Error = r.err.Error()
	}
	if r.info.speed > 0 && r.info.acceleration > 0 {
		f.Configuration = &telemetryLimits{
			MaxVelocity:     slices.Repeat([]float64{r.info.speed}, r.info.dof),
			MaxAcceleration: slices.Repeat([]float64{r.info.acceleration}, r.info.dof),
		}
	}
	for i, p := range r.info.steps {
		var t float64
		switch {
		case i < len(r.planTimes):
			t = r.planTimes[i].Seconds()
		case r.info.moveHZ > 0:
			t = float64(i) / r.info.moveHZ
		}
		f.PlannedTrajectory[i] = plannedJSON{Positions: p, TimeFromStart: t}
	}
	for i, s := range r.sends {
		j := sendJSON{
			Step:       s.step,
			IntendedUS: s.intended.Sub(r.start).Microseconds(),
			SentUS:     s.sent.Sub(r.start).Microseconds(),
		}
		if !s.received.IsZero() {
			us := s.received.Sub(r.start).Microseconds()
			j.ReceivedUS = &us
		}
		f.Sends[i] = j
	}
	dof := min(max(r.info.dof, 0), rtJoints)
	for i := range r.samples {
		s := &r.samples[i]
		f.RealtimeSamples[i] = sampleJSON{
			TimestampUS:         s.ControllerUS,
			HostRecvUS:          s.HostRecv.Sub(r.start).Microseconds(),
			State:               s.State,
			Mode:                s.Mode,
			CmdNum:              s.CmdNum,
			Positions:           s.ActualPos[:dof],
			Velocities:          s.ActualVel[:dof],
			Accelerations:       s.ActualAcc[:dof],
			TargetPositions:     s.TargetPos[:dof],
			TargetVelocities:    s.TargetVel[:dof],
			TargetAccelerations: s.TargetAcc[:dof],
			ActualCurrent:       s.Current[:dof],
			EstimatedTorque:     s.Torque[:dof],
		}
	}
	return f
}
