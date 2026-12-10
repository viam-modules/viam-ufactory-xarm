package arm

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"net"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/test"
)

// gripperWrite is one register write seen by fakeGripperBus.
type gripperWrite struct {
	addr   uint16
	values []uint16
}

// fakeGripperBus speaks the xArm GripperControl passthrough over TCP and models
// the jaws as moving toward the last commanded target at a fixed rate.
type fakeGripperBus struct {
	t  *testing.T
	ln net.Listener

	mu       sync.Mutex
	pos      float64
	target   float64
	rate     float64 // position units per second
	lastTick time.Time
	writes   []gripperWrite
	conns    []net.Conn
	gate     chan struct{} // while set, target writes block until it is closed
	gated    chan struct{} // receives once per target write that hit the gate
	wg       sync.WaitGroup
}

func newFakeGripperBus(t *testing.T, startPos, rate float64) *fakeGripperBus {
	t.Helper()
	var lc net.ListenConfig
	ln, err := lc.Listen(context.Background(), "tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	f := &fakeGripperBus{t: t, ln: ln, pos: startPos, target: startPos, rate: rate, lastTick: time.Now()}
	f.wg.Add(1)
	go f.accept()
	t.Cleanup(f.close)
	return f
}

func (f *fakeGripperBus) close() {
	_ = f.ln.Close()
	f.mu.Lock()
	for _, c := range f.conns {
		_ = c.Close()
	}
	f.mu.Unlock()
	f.wg.Wait()
}

func (f *fakeGripperBus) accept() {
	defer f.wg.Done()
	for {
		c, err := f.ln.Accept()
		if err != nil {
			return
		}
		f.mu.Lock()
		f.conns = append(f.conns, c)
		f.mu.Unlock()
		f.wg.Add(1)
		go f.serve(c)
	}
}

func (f *fakeGripperBus) serve(c net.Conn) {
	defer f.wg.Done()
	for {
		hdr := make([]byte, 7)
		if _, err := io.ReadFull(c, hdr); err != nil {
			return
		}
		params := make([]byte, int(binary.BigEndian.Uint16(hdr[4:6]))-1)
		if _, err := io.ReadFull(c, params); err != nil {
			return
		}
		f.mu.Lock()
		gate, gated := f.gate, f.gated
		f.mu.Unlock()
		if gate != nil && hdr[6] == regMap["GripperControl"] && len(params) >= 5 && params[2] == 0x10 &&
			binary.BigEndian.Uint16(params[3:5]) == gripperTargetPosReg {
			gated <- struct{}{}
			<-gate
		}
		resp := f.handle(hdr[6], params)
		out := make([]byte, 0, 7+len(resp))
		out = append(out, hdr[0:4]...)
		out = binary.BigEndian.AppendUint16(out, uint16(1+len(resp)))
		out = append(out, hdr[6])
		out = append(out, resp...)
		if _, err := c.Write(out); err != nil {
			return
		}
	}
}

func (f *fakeGripperBus) tickLocked() {
	now := time.Now()
	step := f.rate * now.Sub(f.lastTick).Seconds()
	f.lastTick = now
	d := f.target - f.pos
	if math.Abs(d) <= step {
		f.pos = f.target
	} else {
		f.pos += math.Copysign(step, d)
	}
}

func (f *fakeGripperBus) handle(reg byte, p []byte) []byte {
	if reg != regMap["GripperControl"] || len(p) < 7 {
		return []byte{0}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	f.tickLocked()
	fn := p[2]
	addr := binary.BigEndian.Uint16(p[3:5])
	count := binary.BigEndian.Uint16(p[5:7])
	if fn == 0x10 {
		vals := make([]uint16, count)
		for i := range vals {
			vals[i] = binary.BigEndian.Uint16(p[8+2*i:])
		}
		f.writes = append(f.writes, gripperWrite{addr: addr, values: vals})
		switch {
		case addr == gripperTargetPosReg && count == 2:
			f.target = float64(int32(uint32(vals[0])<<16 | uint32(vals[1])))
		case addr == gripperControlModeReg && count == 5 && vals[0] == 1:
			f.target = float64(int32(uint32(vals[3])<<16 | uint32(vals[4])))
		}
		return []byte{0, 0x09, 0x08, 0x10}
	}
	var words []uint16
	switch addr {
	case gripperCurrentPosReg:
		v := uint32(int32(math.Round(f.pos)))
		words = []uint16{uint16(v >> 16), uint16(v & 0xFFFF)}
	case standardGripperStatusReg:
		if f.pos != f.target {
			words = []uint16{gripperStateMotion}
		} else {
			words = []uint16{gripperStateStop}
		}
	default:
		words = make([]uint16, count)
	}
	resp := []byte{0, 0x09, 0x08, 0x03, byte(2 * len(words))}
	for _, w := range words {
		resp = binary.BigEndian.AppendUint16(resp, w)
	}
	return resp
}

// holdTargetWrites makes target writes block until the returned release is called.
func (f *fakeGripperBus) holdTargetWrites() (gated <-chan struct{}, release func()) {
	gate, hit := make(chan struct{}), make(chan struct{}, 16)
	f.mu.Lock()
	f.gate, f.gated = gate, hit
	f.mu.Unlock()
	return hit, func() {
		f.mu.Lock()
		f.gate = nil
		f.mu.Unlock()
		close(gate)
	}
}

func (f *fakeGripperBus) position() float64 {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.tickLocked()
	return f.pos
}

// targets returns every jaw target commanded, through Fn700 or the FnCxx block.
func (f *fakeGripperBus) targets() []int {
	f.mu.Lock()
	defer f.mu.Unlock()
	var out []int
	for _, w := range f.writes {
		switch {
		case w.addr == gripperTargetPosReg && len(w.values) == 2:
			out = append(out, int(int32(uint32(w.values[0])<<16|uint32(w.values[1]))))
		case w.addr == gripperControlModeReg && len(w.values) == 5:
			out = append(out, int(int32(uint32(w.values[3])<<16|uint32(w.values[4]))))
		}
	}
	return out
}

// writesFrom returns a copy of every write from index n on.
func (f *fakeGripperBus) writesFrom(n int) []gripperWrite {
	f.mu.Lock()
	defer f.mu.Unlock()
	return append([]gripperWrite(nil), f.writes[n:]...)
}

func (f *fakeGripperBus) writeCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return len(f.writes)
}

func newTestGripper(t *testing.T, bus *fakeGripperBus, submodel string) *myGripper {
	t.Helper()
	logger := logging.NewTestLogger(t)
	x := &xArm{logger: logger}
	x.gripperConn = newModbusConn(bus.ln.Addr().String(), logger, nil)
	x.cmdConn = x.gripperConn
	t.Cleanup(func() {
		x.gripperConn.lock.Lock()
		defer x.gripperConn.lock.Unlock()
		_ = x.gripperConn.close()
	})
	return &myGripper{
		arm:      x,
		detected: detectedGripper{kind: gripperKindStandard, submodel: submodel},
		speed:    defaultGripperSpeedG2,
		force:    defaultGripperForceG2,
		logger:   logger,
	}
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

// waitForTargets blocks until the fake has seen n jaw targets.
func waitForTargets(t *testing.T, bus *fakeGripperBus, n int) {
	t.Helper()
	waitFor(t, "target write", func() bool { return len(bus.targets()) >= n })
}

type moveResult struct {
	err     error
	elapsed time.Duration
}

func startMove(fn func() error) <-chan moveResult {
	ch := make(chan moveResult, 1)
	start := time.Now()
	go func() {
		err := fn()
		ch <- moveResult{err: err, elapsed: time.Since(start)}
	}()
	return ch
}

func awaitMove(t *testing.T, ch <-chan moveResult) moveResult {
	t.Helper()
	select {
	case r := <-ch:
		return r
	case <-time.After(10 * time.Second):
		t.Fatal("move did not return")
		return moveResult{}
	}
}

func shouldBeCanceled(t *testing.T, err error) {
	t.Helper()
	test.That(t, errors.Is(err, context.Canceled), test.ShouldBeTrue)
}

// recordingArm records the DoCommands the vacuum and Lite grippers send. The
// vacuum seal reads as sealed once setSealed(true) is called.
type recordingArm struct {
	arm.Arm

	mu     sync.Mutex
	cmds   []map[string]any
	sealed bool
}

func (a *recordingArm) DoCommand(_ context.Context, cmd map[string]any) (map[string]any, error) {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.cmds = append(a.cmds, cmd)
	if _, ok := cmd[getVacuumGripperStateKey]; ok {
		return map[string]any{vacuumGripperStateKey: a.sealed}, nil
	}
	return map[string]any{}, nil
}

func (a *recordingArm) setSealed(sealed bool) {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.sealed = sealed
}

// commands returns every command except the vacuum seal reads.
func (a *recordingArm) commands() []map[string]any {
	a.mu.Lock()
	defer a.mu.Unlock()
	var out []map[string]any
	for _, c := range a.cmds {
		if _, ok := c[getVacuumGripperStateKey]; !ok {
			out = append(out, c)
		}
	}
	return out
}

// actions names each command that drives the hardware.
func (a *recordingArm) actions() []string {
	var out []string
	for _, c := range a.commands() {
		switch {
		case c[grabVacuumKey] != nil:
			out = append(out, grabVacuumKey)
		case c[openVacuumKey] != nil:
			out = append(out, openVacuumKey)
		default:
			out = append(out, fmt.Sprint(c[gripperLiteActionKey]))
		}
	}
	return out
}

func isMovingAny(t *testing.T, g resource.Actuator) bool {
	t.Helper()
	m, err := g.IsMoving(context.Background())
	test.That(t, err, test.ShouldBeNil)
	return m
}
