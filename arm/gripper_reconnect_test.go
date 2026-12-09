package arm

import (
	"context"
	"encoding/binary"
	"io"
	"net"
	"sync"
	"testing"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

type gripperWrite struct {
	addr   uint16
	values []uint16
}

// fakeGripperBus is a Modbus-TCP listener that acknowledges every request and records the
// gripper register writes it receives.
type fakeGripperBus struct {
	mu     sync.Mutex
	writes []gripperWrite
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
		f.record(body)
		resp := append([]byte{}, header[:4]...)
		resp = binary.BigEndian.AppendUint16(resp, 2)
		resp = append(resp, header[6], 0)
		if _, err := conn.Write(resp); err != nil {
			return
		}
	}
}

func (f *fakeGripperBus) record(body []byte) {
	const writeFunc, valuesOffset = 0x10, 8
	if len(body) < valuesOffset || body[2] != writeFunc {
		return
	}
	w := gripperWrite{addr: binary.BigEndian.Uint16(body[3:5])}
	for i := valuesOffset; i+1 < len(body); i += 2 {
		w.values = append(w.values, binary.BigEndian.Uint16(body[i:i+2]))
	}
	f.mu.Lock()
	f.writes = append(f.writes, w)
	f.mu.Unlock()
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

	plainSetup := []gripperWrite{
		{gripperEnableReg, []uint16{1}},
		{gripperModeReg, []uint16{0}},
	}
	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, plainSetup)

	// how a controller reboot surfaces: an I/O error resets the socket
	x.gripperConn.lock.Lock()
	x.gripperConn.resetConnection()
	x.gripperConn.lock.Unlock()

	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.take(), test.ShouldResemble, append([]gripperWrite{
		{gripperControlModeReg, []uint16{0}},
		{gripperSpeedReg, []uint16{3000}},
	}, plainSetup...))
}
