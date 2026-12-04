package arm

import (
	"context"
	"testing"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

// takeWrites returns the register writes recorded since the last call.
func (f *fakeGripperBus) takeWrites() []gripperWrite {
	f.mu.Lock()
	defer f.mu.Unlock()
	w := f.writes
	f.writes = nil
	return w
}

func TestSetupGripperRestoresSpeedAfterReconnect(t *testing.T) {
	ctx := context.Background()
	logger := logging.NewTestLogger(t)
	bus := newFakeGripperBus(t, 0, 0)
	addr := bus.ln.Addr().String()

	x := &xArm{logger: logger}
	x.gripperConn = newModbusConn(addr, logger, x.forgetControllerState)
	x.forgetControllerState()

	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, x.setGripperSpeed(ctx, 3000), test.ShouldBeNil)
	bus.takeWrites()

	plainSetup := []gripperWrite{
		{gripperEnableReg, []uint16{1}},
		{gripperModeReg, []uint16{0}},
	}
	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.takeWrites(), test.ShouldResemble, plainSetup)

	// how a controller reboot surfaces: an I/O error resets the socket
	x.gripperConn.lock.Lock()
	x.gripperConn.resetConnection()
	x.gripperConn.lock.Unlock()

	test.That(t, x.setupGripper(ctx), test.ShouldBeNil)
	test.That(t, bus.takeWrites(), test.ShouldResemble, append([]gripperWrite{
		{gripperControlModeReg, []uint16{0}},
		{gripperSpeedReg, []uint16{3000}},
	}, plainSetup...))
}
