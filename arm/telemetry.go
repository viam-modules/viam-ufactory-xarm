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

// Per-move telemetry: one JSON file per move with the plan, each setpoint's due
// and send times, and the controller's real-time joint data. Key names follow
// the UR module's realtime_trajectory files so the same tools read both.
//
// Telemetry must never affect motion: the move goroutine only appends to its
// own slices, and routing and writing run on other goroutines.

// telemetrySampleBuffer holds about four seconds of samples.
const telemetrySampleBuffer = 1024

type moveKind string

const (
	moveKindUnary    moveKind = "unary"
	moveKindDirect   moveKind = "direct"
	moveKindStreamed moveKind = "streamed"
)

// What timed a move's setpoints; plannerNone sends them as given.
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

	// Per-joint planning limits in rad/s and rad/s²; zero means none.
	speed, acceleration float64

	waypoints [][]float64 // the goal positions the caller asked for
	steps     [][]float64 // the setpoints, one per send
}

// sendRecord is when one setpoint was due and sent. received is set only for
// streamed moves: when the point's batch was taken off the channel.
type sendRecord struct {
	step                     int
	received, intended, sent time.Time
}

// moveRecord is one move's telemetry. The move's goroutine owns info,
// planTimes and sends until finish; the logger's mutex guards the rest.
type moveRecord struct {
	l         *moveLogger
	id        string
	info      moveInfo
	planTimes []time.Duration
	sends     []sendRecord

	start        time.Time
	end          time.Time // zero while the move runs
	err          error
	dropsAtStart uint64
	dropsAtEnd   uint64

	samples []realtimeSample
}

type moveLoggerConfig struct {
	dir          string
	resourceName string
	armModel     string
}

// moveLogger writes one telemetry file per move, attaching the real-time
// samples taken while it ran. The operation manager runs one move at a time, so
// each sample belongs to at most one move.
type moveLogger struct {
	cfg    moveLoggerConfig
	logger logging.Logger

	src   <-chan realtimeSample
	drops func() uint64
	write func(*moveRecord) error // a field so tests can stall it
	// lastSample is when the last sample was routed, in Unix nanoseconds.
	lastSample atomic.Int64

	mu sync.Mutex
	// cur is the running move, or the last one until a later sample or the
	// next move closes it out.
	cur    *moveRecord
	ended  []*moveRecord // closed out, waiting to be written
	closed bool

	stop     chan struct{}
	stopOnce sync.Once
	runDone  chan struct{} // closed when run returns
	writing  sync.WaitGroup
}

// prepareTelemetryDir creates the output directory, so the caller can leave
// telemetry off without opening the real-time port when it cannot.
func prepareTelemetryDir(dir string) error {
	if dir == "" {
		return errors.New("no telemetry_output_path set and VIAM_MODULE_DATA is empty")
	}
	if err := os.MkdirAll(dir, 0o750); err != nil {
		return fmt.Errorf("creating telemetry directory: %w", err)
	}
	return nil
}

// newMoveLogger returns an unstarted logger reading samples from src, whose
// drop count is drops. The logger does not own or close src.
func newMoveLogger(cfg moveLoggerConfig, src <-chan realtimeSample, drops func() uint64, logger logging.Logger) *moveLogger {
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

// close writes every finished move and waits for the writes. Safe on nil and
// more than once.
func (l *moveLogger) close() {
	if l == nil {
		return
	}
	l.stopOnce.Do(func() { close(l.stop) })
	<-l.runDone
	l.writing.Wait()
}

// begin starts recording a move. It returns nil when the logger is nil or
// closed, or no sample arrived within realtimeStaleAfter; every moveRecord method
// is safe on nil.
func (l *moveLogger) begin(info moveInfo) *moveRecord {
	if l == nil {
		return nil
	}
	// Without samples the file says nothing about what the arm did, and the
	// move would wait in memory until close for a sample to close it out.
	if time.Since(time.Unix(0, l.lastSample.Load())) > realtimeStaleAfter {
		return nil
	}
	info.waypoints = copyPositions(info.waypoints)
	info.steps = copyPositions(info.steps)
	r := &moveRecord{
		l:            l,
		id:           uuid.NewString(),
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

// copyPositions lets the caller reuse its slices while the record waits.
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

// recordSend appends one send without taking the logger's lock.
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

// finish ends the move with its error, if any. It is written once a later
// sample arrives, the next move begins, or the logger closes.
func (r *moveRecord) finish(err error) {
	if r == nil {
		return
	}
	l := r.l
	now := time.Now()
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.cur != r { // the logger closed during the move
		return
	}
	r.end, r.err = now, err
}

// run routes samples to the current move and writes finished moves.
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

func (l *moveLogger) route(smp realtimeSample) {
	l.lastSample.Store(time.Now().UnixNano())
	l.mu.Lock()
	if r := l.cur; r != nil {
		switch {
		case !r.end.IsZero() && !smp.HostRecv.Before(r.end):
			// Samples arrive in order, so every one from the move is routed.
			l.ended = append(l.ended, r)
			l.cur = nil
		// Drop samples queued before the move began.
		case !smp.HostRecv.Before(r.start):
			r.samples = append(r.samples, smp)
		}
	}
	ready := l.ended
	l.ended = nil
	l.mu.Unlock()
	l.writeAll(ready)
}

// shutdown writes every finished move. A running move is skipped because its
// goroutine may still be appending sends.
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

// writeAll writes each record on its own goroutine, so a slow disk never stalls
// routing. The logger must no longer hold the records.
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

// telemetryFileName matches the UR module's file names.
func (l *moveLogger) telemetryFileName(r *moveRecord) string {
	return fmt.Sprintf("%s_%s_realtime_trajectory.json", r.id, l.cfg.resourceName)
}

func (l *moveLogger) writeFile(r *moveRecord) error {
	data, err := json.Marshal(l.encode(r))
	if err != nil {
		return err
	}
	name := l.telemetryFileName(r)
	// Rename from a hidden name so readers never see a partial file.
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
	// Configuration is absent when no limits of ours shaped the move.
	Configuration *telemetryLimits `json:"configuration,omitempty"`
	Error         string           `json:"error,omitempty"`

	Waypoints         [][]float64   `json:"waypoints_rad,omitempty"`
	PlannedTrajectory []plannedJSON `json:"planned_trajectory"`
	Sends             []sendJSON    `json:"sends"`
	RealtimeSamples   []sampleJSON  `json:"realtime_samples"`

	RealtimeDrops uint64 `json:"realtime_drops"`
}

type telemetryLimits struct {
	MaxVelocity     []float64 `json:"max_velocity_rad_per_sec"`
	MaxAcceleration []float64 `json:"max_acceleration_rad_per_sec2"`
}

type plannedJSON struct {
	Positions     []float64 `json:"positions_rad"`
	TimeFromStart float64   `json:"time_from_start_sec"`
}

// sendJSON times are host microseconds from the start of the move.
type sendJSON struct {
	Step       int    `json:"step"`
	ReceivedUS *int64 `json:"received_us,omitempty"`
	IntendedUS int64  `json:"intended_us"`
	SentUS     int64  `json:"sent_us"`
}

// sampleJSON is one real-time sample. timestamp_us is the controller's clock;
// host_recv_us is host microseconds from the start of the move.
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
		MoveID:            r.id,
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
		RealtimeDrops:     r.dropsAtEnd - r.dropsAtStart,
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
	dof := min(max(r.info.dof, 0), realtimeJoints)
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
