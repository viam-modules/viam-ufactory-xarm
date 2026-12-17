package arm

import (
	"context"
	"encoding/binary"
	"io"
	"math"
	"net"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

type gripperWrite struct {
	addr   uint16
	values []uint16
}

// fakeGripperBus is a Modbus-TCP listener that acknowledges every request and records the
// gripper register writes it receives. It also answers gripper position and status reads,
// moving the jaws from pos toward the last commanded target at rate units per second.
type fakeGripperBus struct {
	mu       sync.Mutex
	writes   []gripperWrite
	pos      float64
	target   float64
	rate     float64
	lastTick time.Time
}

func (f *fakeGripperBus) serve(t *testing.T) string {
	t.Helper()
	var lc net.ListenConfig
	ln, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	t.Cleanup(func() { _ = ln.Close() })
	go func() {
		for {
			conn, err := ln.Accept()
			if err != nil {
				return
			}
			go f.handle(conn)
		}
	}()
	return ln.Addr().String()
}

func (f *fakeGripperBus) handle(conn net.Conn) {
	defer func() { _ = conn.Close() }()
	header := make([]byte, 7)
	for {
		if _, err := io.ReadFull(conn, header); err != nil {
			return
		}
		body := make([]byte, binary.BigEndian.Uint16(header[4:6])-1)
		if _, err := io.ReadFull(conn, body); err != nil {
			return
		}
		params := f.record(body)
		resp := append([]byte{}, header[:4]...)
		resp = binary.BigEndian.AppendUint16(resp, uint16(1+len(params)))
		resp = append(resp, header[6])
		resp = append(resp, params...)
		if _, err := conn.Write(resp); err != nil {
			return
		}
	}
}

// record handles one request and returns the response parameters.
func (f *fakeGripperBus) record(body []byte) []byte {
	const readFunc, writeFunc, valuesOffset = 0x03, 0x10, 8
	f.mu.Lock()
	defer f.mu.Unlock()
	f.tickLocked()
	if len(body) >= 7 && body[2] == readFunc {
		var words []uint16
		switch binary.BigEndian.Uint16(body[3:5]) {
		case gripperCurrentPosReg:
			v := uint32(int32(math.Round(f.pos)))
			words = []uint16{uint16(v >> 16), uint16(v)}
		case standardGripperStatusReg:
			words = []uint16{gripperStateStop}
			if f.pos != f.target {
				words = []uint16{gripperStateMotion}
			}
		default:
			words = make([]uint16, binary.BigEndian.Uint16(body[5:7]))
		}
		resp := []byte{0, 0x09, 0x08, readFunc, byte(2 * len(words))}
		for _, w := range words {
			resp = binary.BigEndian.AppendUint16(resp, w)
		}
		return resp
	}
	if len(body) < valuesOffset || body[2] != writeFunc {
		return []byte{0}
	}
	w := gripperWrite{addr: binary.BigEndian.Uint16(body[3:5])}
	for i := valuesOffset; i+1 < len(body); i += 2 {
		w.values = append(w.values, binary.BigEndian.Uint16(body[i:i+2]))
	}
	f.writes = append(f.writes, w)
	if t, ok := jawTarget(w); ok {
		f.target = float64(t)
	}
	return []byte{0}
}

// jawTarget returns the jaw target a write commands, through Fn700 or the FnCxx force block.
func jawTarget(w gripperWrite) (int, bool) {
	switch {
	case w.addr == gripperTargetPosReg && len(w.values) == 2:
		return int(int32(uint32(w.values[0])<<16 | uint32(w.values[1]))), true
	case w.addr == gripperControlModeReg && len(w.values) == 5 && w.values[0] == 1:
		return int(int32(uint32(w.values[3])<<16 | uint32(w.values[4]))), true
	}
	return 0, false
}

func (f *fakeGripperBus) tickLocked() {
	now := time.Now()
	if !f.lastTick.IsZero() {
		step, d := f.rate*now.Sub(f.lastTick).Seconds(), f.target-f.pos
		if math.Abs(d) <= step {
			f.pos = f.target
		} else {
			f.pos += math.Copysign(step, d)
		}
	}
	f.lastTick = now
}

func (f *fakeGripperBus) position() float64 {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.tickLocked()
	return f.pos
}

// targets returns every jaw target commanded since the last take.
func (f *fakeGripperBus) targets() []int {
	f.mu.Lock()
	defer f.mu.Unlock()
	var out []int
	for _, w := range f.writes {
		if t, ok := jawTarget(w); ok {
			out = append(out, t)
		}
	}
	return out
}

func (f *fakeGripperBus) take() []gripperWrite {
	f.mu.Lock()
	defer f.mu.Unlock()
	w := f.writes
	f.writes = nil
	return w
}

func TestSetupGripperRestoresSpeedAfterReconnect(t *testing.T) {
	ctx := context.Background()
	logger := logging.NewTestLogger(t)
	bus := &fakeGripperBus{}
	addr := bus.serve(t)

	x := &xArm{logger: logger}
	x.gripperConn = newModbusConn(addr, logger, x.forgetControllerState)
	x.forgetControllerState()

	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, x.setGripperSpeed(ctx, 3000), test.ShouldBeNil)
	bus.take()

	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldBeEmpty)

	// how a controller reboot surfaces: an I/O error resets the socket
	x.gripperConn.lock.Lock()
	x.gripperConn.resetConnection()
	x.gripperConn.lock.Unlock()

	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, []gripperWrite{
		{gripperControlModeReg, []uint16{0}},
		{gripperSpeedReg, []uint16{3000}},
		{gripperEnableReg, []uint16{1}},
		{gripperModeReg, []uint16{0}},
	})
}

func TestSetupGripperRerunsAfterWritesThatLeavePositionMode(t *testing.T) {
	ctx := context.Background()
	plainSetup := []gripperWrite{
		{gripperEnableReg, []uint16{1}},
		{gripperModeReg, []uint16{0}},
	}
	for _, tc := range []struct {
		name  string
		write gripperWrite
		setup []gripperWrite
	}{
		{"force block", gripperWrite{gripperControlModeReg, []uint16{1, 2000, 50, 0, 0}},
			append([]gripperWrite{{gripperControlModeReg, []uint16{0}}}, plainSetup...)},
		{"disable", gripperWrite{gripperEnableReg, []uint16{0}}, plainSetup},
		{"speed mode", gripperWrite{gripperModeReg, []uint16{1}}, plainSetup},
		{"error reset", gripperWrite{gripperResetErrorReg, []uint16{1}}, plainSetup},
	} {
		t.Run(tc.name, func(t *testing.T) {
			logger := logging.NewTestLogger(t)
			bus := &fakeGripperBus{}
			x := &xArm{logger: logger}
			x.gripperConn = newModbusConn(bus.serve(t), logger, nil)
			test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
			test.That(t, x.writeGripperRegisters(ctx, tc.write.addr, tc.write.values), test.ShouldBeNil)
			bus.take()

			test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
			test.That(t, bus.take(), test.ShouldResemble, tc.setup)
		})
	}
}

func TestSetupGripperRerunsAfterFailedExchange(t *testing.T) {
	ctx := context.Background()
	logger := logging.NewTestLogger(t)
	bus := &fakeGripperBus{}
	x := &xArm{logger: logger}
	live := newModbusConn(bus.serve(t), logger, nil)
	x.gripperConn = live
	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	bus.take()

	var lc net.ListenConfig
	ln, err := lc.Listen(ctx, "tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	dead := ln.Addr().String()
	test.That(t, ln.Close(), test.ShouldBeNil)
	x.gripperConn = newModbusConn(dead, logger, nil)
	_, err = x.getGripperPosition(ctx)
	test.That(t, err, test.ShouldNotBeNil)

	x.gripperConn = live
	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, []gripperWrite{
		{gripperEnableReg, []uint16{1}},
		{gripperModeReg, []uint16{0}},
	})
}
