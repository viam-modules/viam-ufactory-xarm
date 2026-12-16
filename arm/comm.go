package arm

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"net"
	"slices"
	"strconv"
	"strings"
	"sync"
	"time"

	"go.uber.org/multierr"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/ml"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
	rutils "go.viam.com/rdk/utils"
	"go.viam.com/utils"
	"gorgonia.org/tensor"
)

const servoMotionMode = 1
const manualMode = 2
const errorState = 1 << 6
const warningState = 1 << 5
const notReadyForMotionState = 1 << 4
const ftSensorValueCount = 6
const isHoldingWord = 0x0202

// F/T fault codes whose firmware handler runs the stop-FT path, which turns the
// sensor's sampling-enabled flag off. ClearError does not turn it back on.
const (
	errCodeFTRead     = 0x32
	errCodeFTOverload = 0x35
)

// ftRestoreCooldown bounds how often a cleared F/T fault re-enables sampling.
// The controller re-runs its overload check on every control cycle, so a tool
// that is still loaded past the limit re-trips the fault on the first sample
// after the enable. Without a cooldown, every subsequent command would pay for
// another clear-and-retrip round trip.
const ftRestoreCooldown = 10 * time.Second

var regMap = map[string]byte{
	"Version":        0x01,
	"ActualCurrent":  0x05,
	"Shutdown":       0x0A,
	"ToggleServo":    0x0B,
	"SetState":       0x0C,
	"GetState":       0x0D,
	"CmdCount":       0x0E,
	"GetError":       0x0F,
	"ClearError":     0x10,
	"ClearWarn":      0x11,
	"SetMode":        0x13,
	"P2PJoint":       0x17,
	"MoveJoints":     0x1D,
	"ZeroJoints":     0x19,
	"JointPos":       0x2A,
	"Sensitivity":    0x25,
	"SetLoadParam":   0x24,
	"SetBound":       0x34,
	"EnableBound":    0x34,
	"CurrentTorque":  0x37,
	"FTSensorData":   0xC8,
	"FTSensorEnable": 0xC9,
	"FTSensorZero":   0xCE,
	"SetEEModel":     0x4E,
	"ServoError":     0x6A,
	"GripperControl": 0x7C,
	"VacuumControl":  0x7F,
	"LoadID":         0xCC,
	"VacuumState":    0x80,
}

const (
	ioControlParameterWord1High = 257
	ioControlParameterWord2High = 514
	ioControlParameterWord1Low  = 256
	ioControlParameterWord2Low  = 512
)

type cmd struct {
	tid    uint16
	prot   uint16
	reg    byte
	params []byte
}

func (c *cmd) bytes() []byte {
	var bin []byte
	uintBin := make([]byte, 2)
	binary.BigEndian.PutUint16(uintBin, c.tid)
	bin = append(bin, uintBin...)
	binary.BigEndian.PutUint16(uintBin, c.prot)
	bin = append(bin, uintBin...)
	binary.BigEndian.PutUint16(uintBin, 1+uint16(len(c.params))) //nolint:gosec
	bin = append(bin, uintBin...)
	bin = append(bin, c.reg)
	bin = append(bin, c.params...)
	return bin
}

// modbusConn encapsulates a single TCP connection to the xArm controller.
// Each instance owns its own lock and Transaction ID counter so that distinct
// instances (e.g. a separate gripper-bus connection on port 503) can run truly
// in parallel against the controller without contending on a shared mutex.
type modbusConn struct {
	addr    string // host:port
	logger  logging.Logger
	onReset func() // optional callback invoked after the socket is reset

	lock sync.Mutex
	conn net.Conn
	tid  uint16
}

func newModbusConn(addr string, logger logging.Logger, onReset func()) *modbusConn {
	return &modbusConn{addr: addr, logger: logger, onReset: onReset}
}

func (m *modbusConn) connect(ctx context.Context) error {
	m.resetConnection()

	var d net.Dialer
	c, err := d.DialContext(ctx, "tcp", m.addr)
	if err != nil {
		return err
	}
	m.conn = c
	return nil
}

// close shuts down the socket. Safe to call multiple times.
func (m *modbusConn) close() error {
	if m.conn == nil {
		return nil
	}
	err := m.conn.Close()
	m.conn = nil
	return err
}

func (m *modbusConn) resetConnection() {
	if m.conn != nil {
		if err := m.conn.Close(); err != nil {
			m.logger.Infof("error closing old socket %s: %v", m.addr, err)
		}
		m.conn = nil
	}
	if m.onReset != nil {
		m.onReset()
	}
}

func (m *modbusConn) newCmd(reg byte) cmd {
	m.tid++
	return cmd{tid: m.tid, prot: 2, reg: reg}
}

func (m *modbusConn) send(ctx context.Context, c cmd, checkError bool) (cmd, error) {
	resp, err := m.writeBytes(ctx, c)
	if err != nil {
		return cmd{}, err
	}

	// check the error returned by the response
	if checkError {
		state := resp.params[0]
		// the 2nd and 3rd MSB in state byte indicate if there
		// is an error or warning respectively.
		if state&(errorState|warningState) != 0 {
			params, err := m.getErrorParams(ctx)
			if err != nil {
				return cmd{}, err
			}
			errCode := params[1]
			if errCode == errCodeCollision {
				// overcurrent estop has occurred, must be manually cleared by user.
				return cmd{}, fmt.Errorf("collision caused overcurrent: ensure robot is clear of obstacles and clear error " +
					"through UFACTORY Studio or clear_error do command")
			}
			// Any other errors are cleared automatically by the driver.
			return cmd{}, decodeError(params)
		}
	}
	return resp, err
}

func (m *modbusConn) writeBytes(ctx context.Context, c cmd) (cmd, error) {
	m.lock.Lock()
	defer m.lock.Unlock()

	if m.conn == nil { // THIS HAS TO BE DONE INSIDE THE LOCK
		if err := m.connect(ctx); err != nil {
			m.resetConnection()
			return cmd{}, err
		}
	}

	if err := ctx.Err(); err != nil {
		return cmd{}, err
	}

	b := c.bytes()
	// add deadline so we aren't waiting forever
	if err := m.conn.SetDeadline(time.Now().Add(5 * time.Second)); err != nil {
		m.resetConnection()
		return cmd{}, err
	}
	if _, err := m.conn.Write(b); err != nil {
		m.resetConnection()
		return cmd{}, err
	}
	return m.responseInLock()
}

// responseInLock reads the reply to the request just written. It ignores the caller's context on
// purpose: a reply abandoned mid-read leaves its bytes on the socket, so the connection has to be
// reset, which drops every caller sharing it and makes the arm re-push its controller settings.
// The socket deadline set in writeBytes bounds the read instead.
func (m *modbusConn) responseInLock() (cmd, error) {
	buf := make([]byte, 7)
	if _, err := io.ReadFull(m.conn, buf); err != nil {
		m.resetConnection()
		return cmd{}, err
	}
	c := cmd{}
	c.tid = binary.BigEndian.Uint16(buf[0:2])
	c.prot = binary.BigEndian.Uint16(buf[2:4])
	c.reg = buf[6]
	length := binary.BigEndian.Uint16(buf[4:6])
	if length == 0 {
		m.resetConnection()
		return cmd{}, errors.New("modbus reply header has a zero length")
	}
	c.params = make([]byte, length-1)
	if _, err := io.ReadFull(m.conn, c.params); err != nil {
		m.resetConnection()
		return cmd{}, err
	}
	return c, nil
}

// getErrorParams queries the GetError register on this connection. Used by
// send() when the response state byte indicates a fault. Lives on modbusConn
// because the error-clear sequence must run on the same socket as the failed
// command.
func (m *modbusConn) getErrorParams(ctx context.Context) ([]byte, error) {
	c := m.newCmd(regMap["GetError"])
	resp, err := m.writeBytes(ctx, c)
	if err != nil {
		return nil, err
	}
	if len(resp.params) < 3 {
		return nil, errors.New("bad arm error query response")
	}
	return resp.params, nil
}

// Thin xArm-level wrappers that route to the command connection (port 502)
// by default. Most existing callers stay unchanged. Gripper-bus helpers
// (those using GripperControl/RS485_RTU) call x.gripperConn.send directly via
// gripperPreamble so they pick up the port 503 connection when it's
// available.

func (x *xArm) newCmd(reg byte) cmd {
	return x.cmdConn.newCmd(reg)
}

func (x *xArm) send(ctx context.Context, c cmd, checkError bool) (cmd, error) {
	if x.closed.Load() {
		return cmd{}, errors.New("closed")
	}
	return x.cmdConn.send(ctx, c, checkError)
}

func (x *xArm) getErrorParams(ctx context.Context) ([]byte, error) {
	return x.cmdConn.getErrorParams(ctx)
}

// forgetControllerState marks the settings this driver pushes to the controller as possibly
// lost. A dropped socket is how a controller reboot shows up, and a reboot reverts the TCP
// payload and the gripper's speed and control mode, so the next start() re-checks the payload
// and the next setupGripper clears the control mode and re-applies the configured speed.
func (x *xArm) forgetControllerState() {
	x.payloadChecked.Store(false)
	x.gripperControlMode.Store(true)
	x.gripperPositionReady.Store(false)
}

func (x *xArm) connect(ctx context.Context) error {
	return x.cmdConn.connect(ctx)
}

// checkServoErrors will query the individual servos for any servo-specific
// errors. It may be useful for troubleshooting but as the SDK does not call
// it directly ever, we probably don't need to either during normal operation.
func (x *xArm) CheckServoErrors(ctx context.Context) error {
	c := x.newCmd(regMap["ServoError"])
	e, err := x.send(ctx, c, false)
	if err != nil {
		return err
	}
	if len(e.params) < 18 {
		return errors.New("bad servo error query response")
	}

	// Get error codes for all (8) servos.
	// xArm 6 has 6, xArm 7 has 7, and plus one in the xArm gripper
	for i := 1; i < 9; i++ {
		errCode := e.params[i*2]
		errMsg, isErr := servoErrorMap[errCode]
		if isErr {
			err = multierr.Append(err, errors.New(errMsg))
		}
	}
	return err
}
func (x *xArm) checkReadyState(ctx context.Context, enableMotion bool) error {
	// read the current arm state
	// bit6 is 1 if there is an error
	// bit5 is 1 if there is a warning
	// bit4 is 1 if not ready for motion
	currentState, err := x.getErrorParams(ctx)
	if err != nil {
		// most likely indicative of a communication issue
		return multierr.Combine(fmt.Errorf("cannot check the state of the arm, check communication configuration"), err)
	}

	if currentState[0]&errorState != 0 {
		// Capture the code before clearing it. The reply to ClearError carries only a
		// state byte, so this is the last chance to see which fault we recovered from.
		clearedCode := currentState[1]

		// we are in error state, we will attempt to clear the error
		// if we fail we will return the error code
		c := x.newCmd(regMap["ClearError"])
		newState, err := x.send(ctx, c, false)
		x.markStateWrite()
		if err != nil {
			return multierr.Combine(fmt.Errorf("unable to reset the error %w", errors.New(armBoxErrorMap[currentState[1]])), err)
		}
		if newState.params[0]&errorState != 0 {
			return fmt.Errorf("the arm is in an error state and couldn't be reset, check if the e-stopped is released. Error is %w ",
				errors.New(armBoxErrorMap[currentState[1]]))
		}
		// Callers that only read, like JointPositions, clear errors too, so this
		// line may be the only trace of a fault raised during another operation.
		x.logger.Warnf("cleared controller error: %v", controllerError(clearedCode))

		// Clearing an F/T fault does not restart the sensor; replay the enable.
		x.restoreFTSensor(ctx, clearedCode)
	}
	if currentState[0]&warningState != 0 {
		// we are in warning state, we will attempt to clear the warning
		// if we fail we will return the warning code
		c := x.newCmd(regMap["ClearWarn"])
		newState, err := x.send(ctx, c, false)
		x.markStateWrite()
		if err != nil {
			return multierr.Combine(fmt.Errorf("unable to reset the warning %w", errors.New(armBoxWarnMap[currentState[2]])), err)
		}
		if newState.params[0]&warningState != 0 {
			return fmt.Errorf("the arm is in an error state and couldn't be reset, check if the e-stopped is released. Error is %w ",
				errors.New(armBoxWarnMap[currentState[2]]))
		}
		x.logger.Infof("cleared controller warning: %s (code 0x%02x)", armBoxWarnMap[currentState[2]], currentState[2])
	}
	if currentState[0]&notReadyForMotionState != 0 && enableMotion {
		// Check if we're intentionally in manual mode - if so, don't "fix" it
		if r, err := x.reportAfterStateWrite(ctx); err == nil && r.Mode == manualMode {
			x.logger.Debug("Arm is in manual mode, skipping motion ready check")
			return nil
		}
		x.logger.Error("motion not ready will enable it")
		return multierr.Combine(x.setMotionMode(ctx, servoMotionMode), x.setMotionState(ctx, 0))
	}
	return nil
}

// setMotionState sets the motion state of the arm.
// Useful states:
// 0: Servo motion mode
// 3: Suspend current movement
// 4: Stop all motion, restart system
func (x *xArm) setMotionState(ctx context.Context, state byte) error {
	c := x.newCmd(regMap["SetState"])
	c.params = append(c.params, state)
	_, err := x.send(ctx, c, true)
	x.markStateWrite()
	return err
}

// setMotionMode sets the motion mode of the arm.
// 0: Position Control Mode, i.e. "normal" mode
// 1: Servoj mode. This mode will immediately execute joint positions at the fastest available speed and is intended
// for streaming large numbers of joint positions to the arm.
// 2: Joint teaching mode, not useful right now
func (x *xArm) setMotionMode(ctx context.Context, state byte) error {
	c := x.newCmd(regMap["SetMode"])
	c.params = append(c.params, state)
	_, err := x.send(ctx, c, true)
	x.markStateWrite()
	return err
}

// toggleServos toggles the servos on or off.
// True enables servos and disengages brakes.
// False disables servos without engaging brakes.
func (x *xArm) toggleServos(ctx context.Context, enable bool) error {
	c := x.newCmd(regMap["ToggleServo"])
	var enByte byte
	if enable {
		enByte = 1
	}
	c.params = append(c.params, 8, enByte)
	_, err := x.send(ctx, c, true)
	x.markStateWrite()
	return err
}

// markStateWrite records that a command that can change the controller's mode
// or state was just sent, so readers of richStream wait for a packet that
// arrived after it. Call it whether or not the command succeeded: a
// failed command may still have been applied.
func (x *xArm) markStateWrite() {
	now := time.Now()
	x.stateWrite.Store(&now)
}

// lastStateWrite returns when markStateWrite was last called, or the zero time
// if never.
func (x *xArm) lastStateWrite() time.Time {
	if t := x.stateWrite.Load(); t != nil {
		return *t
	}
	return time.Time{}
}

// reportAfterStateWrite returns the first rich report packet received after the
// last markStateWrite, waiting up to richConfirmTimeout for it.
func (x *xArm) reportAfterStateWrite(ctx context.Context) (richReport, error) {
	return x.richStream.waitForReport(ctx, x.lastStateWrite(), richConfirmTimeout, nil)
}

// start puts the arm in servo mode, or position mode when direct, ready for
// motion. It skips the setup when the rich report shows the arm is already
// there.
func (x *xArm) start(ctx context.Context, direct bool) error {
	mode := byte(servoMotionMode)
	if direct {
		mode = 0
	}

	r, err := x.reportAfterStateWrite(ctx)
	if err == nil && r.Mode == mode && r.ErrorCode == 0 && r.WarnCode == 0 && r.readyForMotion(x.dof) {
		return nil
	}
	if err != nil {
		x.logger.Debugf("cannot tell the arm's mode from the controller report, setting it up: %v", err)
	}
	return x.setupMotion(ctx, mode)
}

// setupMotion clears errors, enables the servos and puts the arm in mode with
// state 0, whatever the rich report says it is in.
func (x *xArm) setupMotion(ctx context.Context, mode byte) error {
	if err := x.checkReadyState(ctx, false); err != nil {
		return err
	}

	err := x.toggleServos(ctx, true)
	if err != nil {
		return err
	}

	if !x.payloadChecked.Load() {
		if err := x.ensureTCPPayload(ctx, false); err != nil {
			return err
		}
	}

	err = x.setMotionMode(ctx, mode)
	if err != nil {
		return err
	}
	if err := x.setMotionState(ctx, 0); err != nil {
		return err
	}
	return x.confirmMode(ctx, mode)
}

// confirmMode waits for the rich report to show the controller in mode and
// ready for motion. The commands that set a mode succeed before the controller
// has run the mode, so a fault the mode itself triggers only shows up here: it
// fails if the rich report shows a controller error, or after richConfirmTimeout
// still shows another mode or an arm that is not ready, such as one whose
// servos are still disabled after an e-stop.
//
// When richStream is unavailable it only warns, since that says nothing about
// the arm, and the module must keep working without the rich report port.
func (x *xArm) confirmMode(ctx context.Context, mode byte) error {
	since := x.lastStateWrite()
	r, err := x.richStream.waitForReport(ctx, since, richConfirmTimeout, func(r richReport) bool {
		return (r.Mode == mode && r.readyForMotion(x.dof)) || r.ErrorCode != 0
	})
	if err != nil {
		if ctx.Err() != nil {
			return ctx.Err()
		}
		if _, streamErr := x.richStream.latestReport(); streamErr != nil {
			x.logger.Warnf("cannot confirm the arm switched to mode %d, controller report unavailable: %v", mode, err)
			return nil //nolint:nilerr // an unavailable rich report must not fail the mode change
		}
		// A fault raised and then cleared by a concurrent checkReadyState
		// leaves the arm stopped with no error code to show, so point at the
		// log line that clear leaves.
		return fmt.Errorf("controller did not switch to mode %d and become ready: it reports mode %d state %d, "+
			"servos enabled %08b, brakes released %08b; check the logs for a cleared controller error",
			mode, r.Mode, r.State, r.EnableMask, r.BrakeMask)
	}
	if r.ErrorCode != 0 {
		return fmt.Errorf("controller reported an error after switching to mode %d: %w", mode, controllerError(r.ErrorCode))
	}
	x.logger.Debugf("controller report shows mode %d state %d %v after setting it",
		mode, r.State, time.Since(since).Round(time.Millisecond))
	return nil
}

// enterManualMode puts the arm into manual mode (joint teaching mode).
// In mode 2, the arm enters zero gravity mode with automatic gravity compensation,
// allowing free movement by hand. Servos remain active to provide gravity
// compensation torque - do NOT disable them or the arm will sag.
func (x *xArm) enterManualMode(ctx context.Context) error {
	x.logger.Info("Entering manual mode (zero gravity mode)")

	// Clear any errors before entering manual mode
	if err := x.checkReadyState(ctx, false); err != nil {
		x.logger.Warnf("Could not fully clear ready state: %v", err)
	}

	// An e-stop disables the servos and engages the brakes, and clearing its
	// error does not undo that. Without this the controller accepts mode 2 but
	// stays not ready (state 5), leaving the arm locked.
	if err := x.toggleServos(ctx, true); err != nil {
		return fmt.Errorf("failed to enable servos before manual mode: %w", err)
	}

	// It appears that the xArm controller cannot transition from mode 1 (servoJ)
	// to mode 2 (teach mode)
	// As a work around we transition the controller to mode 0 (position) then
	// to teach mode preventing having to call enterManualMode twice
	if err := x.setMotionMode(ctx, 0); err != nil {
		return fmt.Errorf("failed to set position mode before manual: %w", err)
	}
	if err := x.setMotionState(ctx, 0); err != nil {
		return fmt.Errorf("failed to activate position mode before manual: %w", err)
	}

	// Gravity compensation in manual mode relies on the controller's payload
	// model; a wrong one makes the arm drift or fight the user. Re-check it on
	// every entry because UFACTORY Studio can change it at any time.
	if err := x.ensureTCPPayload(ctx, true); err != nil {
		return fmt.Errorf("failed to check TCP payload before manual mode: %w", err)
	}

	// Set motion mode to 2 (manual/teaching mode)
	// The firmware keeps servos active with only gravity-compensating torque,
	// so the arm holds position but can be freely moved by hand.
	if err := x.setMotionMode(ctx, manualMode); err != nil {
		return fmt.Errorf("failed to set manual mode: %w", err)
	}

	// Set motion state to 0 to activate the mode
	if err := x.setMotionState(ctx, 0); err != nil {
		return fmt.Errorf("failed to activate manual mode: %w", err)
	}

	if err := x.confirmMode(ctx, manualMode); err != nil {
		return fmt.Errorf("failed to enter manual mode: %w", err)
	}
	x.logger.Info("Manual mode enabled - arm is freely moveable by hand with gravity compensation")

	return nil
}

// exitManualMode exits manual mode and returns the arm to normal operation.
func (x *xArm) exitManualMode(ctx context.Context) error {
	x.manualExit.cancel()
	x.logger.Info("Exiting manual mode")

	if err := x.setupMotion(ctx, servoMotionMode); err != nil {
		return fmt.Errorf("failed to exit manual mode: %w", err)
	}

	x.logger.Info("Manual mode exited - arm ready for programmatic commands")
	return nil
}

// Close shuts down the arm servos and engages brakes.
func (x *xArm) Close(ctx context.Context) error {
	x.manualExit.cancel()
	// The move logger reads from both streams, so it closes first.
	x.moveLogger.close()
	x.realtimeStream.close()
	x.richStream.close()
	if x.proxyServer != nil {
		x.stopProxy()
	}

	if x.cmdConn == nil || x.cmdConn.conn == nil {
		x.closed.Store(true)
		return nil
	}

	stopErr := x.setMotionState(ctx, 3)
	closeErr := x.cmdConn.close()
	var gripperCloseErr error
	if x.gripperConn != nil && x.gripperConn != x.cmdConn {
		gripperCloseErr = x.gripperConn.close()
	}
	err := multierr.Combine(stopErr, closeErr, gripperCloseErr)

	if err != nil {
		x.logger.Warnf("closing connection failed: %v", err)
	}

	x.closed.Store(true)

	return err
}

func (x *xArm) MoveThroughJointPositions(
	ctx context.Context,
	positions [][]referenceframe.Input,
	opts *arm.MoveOptions,
	extra map[string]any,
) error {
	mo := x.moveOptions(opts, extra)
	return x.internalMoveThroughJointPositions(ctx, positions, mo)
}

func (x *xArm) internalMoveThroughJointPositions(
	ctx context.Context,
	positions [][]referenceframe.Input,
	mo moveOptions,
) error {
	ctx, done := x.opMgr.New(ctx)
	defer done()

	if mo.direct && len(positions) > 1 {
		return fmt.Errorf("direct only work with 1 position, send %d", len(positions))
	}

	if err := x.checkReadyState(ctx, true); err != nil {
		return err
	}

	for _, goal := range positions {
		// check that joint positions are not out of bounds
		if err := arm.CheckDesiredJointPositions(ctx, x, goal); err != nil {
			return err
		}
	}

	armRawSteps := positions
	info := moveInfo{kind: moveKindUnary, planner: plannerNone, dof: x.dof, moveHZ: mo.moveHZ, waypoints: positions}
	if mo.direct {
		// The controller plans position-mode moves at these limits.
		info.kind = moveKindDirect
		info.speed, info.acceleration = mo.speed, mo.acceleration
	}
	if x.trajGen != nil {
		curPos, err := x.JointPositions(ctx, nil)
		if err != nil {
			return err
		}
		trajSteps, speed, accel, err := x.createTrajGenSteps(ctx, curPos, positions)
		if err != nil {
			return err
		}
		// trajectory generation thinks we are already at our goal, so don't move.
		if trajSteps == nil {
			return nil
		}
		armRawSteps = trajSteps
		info.planner, info.speed, info.acceleration = plannerTrajGen, speed, accel
	} else if !mo.direct && mo.interpolate {
		curPos, err := x.JointPositions(ctx, nil)
		if err != nil {
			return err
		}
		armRawSteps, err = x.createRawJointSteps(curPos, positions, mo)
		if err != nil {
			return err
		}
		info.planner, info.speed, info.acceleration = plannerRaw, mo.speed, mo.acceleration
	}

	info.steps = armRawSteps
	mv := x.moveLogger.begin(info)
	err := x.executeInputs(ctx, armRawSteps, mo, mv)
	mv.finish(err)
	return err
}

// MoveThroughJointPositionsStreamed executes a trajectory that arrives incrementally over a channel,
// rather than all at once the way the unary `MoveThroughJointPositions` does.
//
// Servo mode (see `setMotionMode`) is already an interface for streaming joint setpoints to the arm,
// and `executeInputs` already drives it by pacing one setpoint per tick. Streaming reuses that: it
// takes setpoints from the caller's channel instead of a precomputed slice, and paces each send by
// the `Time` the caller stamped on the point instead of a fixed `moveHZ`. This handler goroutine
// reads `batches` and paces the sends itself; there is no background worker.
//
// The framework owns both channels: it fills and closes `batches`, and it closes `responses` after
// this method returns. We only read `batches`, only write `responses`, and close neither.
func (x *xArm) MoveThroughJointPositionsStreamed(
	ctx context.Context,
	batches <-chan []arm.TrajectoryPoint,
	responses chan<- arm.Response,
	extra map[string]any,
) (err error) {
	// Register as the single in-flight operation, as the unary path does. A `Stop` calls `opMgr.New`
	// again, which cancels the `ctx` returned here and drops us out of the paced wait.
	ctx, done := x.opMgr.New(ctx)
	defer done()

	mo := x.moveOptions(nil, extra)
	// Streaming is always servo-mode; a paced setpoint feed has no meaning in point-to-point mode, so
	// we ignore a `direct` setting from `extra`.
	mo.direct = false

	// start() trusts the rich report, which can trail the controller by a packet, so an arm that
	// just dropped out of motion-ready (after a rejected stream, a parameter change, etc.) could
	// silently ignore every setpoint. Check the arm itself, as the unary path does.
	if err := x.checkReadyState(ctx, true); err != nil {
		return err
	}

	if err := x.start(ctx, false); err != nil {
		return err
	}

	mv := x.moveLogger.begin(moveInfo{kind: moveKindStreamed, planner: plannerCaller, dof: x.dof})
	defer func() { mv.finish(err) }()

	// Point times are relative to the start of the motion; the first point is at t=0. We anchor
	// wall-clock to the moment we send the point that starts the arm moving and schedule every later
	// send for `anchor` plus the point's `Time`, which follows the trajectory's own clock rather than
	// letting a per-step sleep accumulate drift. A point that is already past due when it arrives,
	// because the producer is starving us, sends immediately with no wait; the arm holds its last
	// setpoint until we catch up. Keeping the arm fed is the caller's contract, not ours to repair.
	var anchor time.Time
	// Each point is sent when the wait for the previous one ends, so it is due at anchor+prevTime.
	var prevTime time.Duration
	validator := newTrajectoryStreamValidator()

	velLimits, accLimits := streamLimits(x.model, mo, x.conf.streamLimitToleranceRatio())

	// Read batches until the client ends the stream or the operation is cancelled. We select on
	// `ctx.Done()` rather than plainly ranging over `batches`: a cancellation, whether a `Stop`, a
	// client disconnect, resource close, or module shutdown, must drop us out even if the framework
	// never closes `batches`, which it does not guarantee on every teardown path. A blocked receive
	// here would otherwise wedge the handler goroutine and, with it, shutdown.
	for {
		var batch []arm.TrajectoryPoint
		select {
		case <-ctx.Done():
			return ctx.Err()
		case b, ok := <-batches:
			if !ok {
				// The client half-closed its send, so the trajectory is complete. Wait for the arm to
				// settle before reporting done, the same tail the unary path runs.
				return x.waitForMotionStop(ctx)
			}
			batch = b
		}
		received := time.Now()

		for _, p := range batch {
			if err := validator.validate(p, velLimits, accLimits); err != nil {
				return err
			}
			// The servo command encodes one value per joint, so a point whose `Positions` length does
			// not match the arm's DOF cannot be encoded. This check is arm-specific and stays here even
			// when the shape validation above moves to RDK.
			if len(p.Positions) != x.dof {
				return fmt.Errorf("trajectory point has %d joint positions, arm has %d DOF", len(p.Positions), x.dof)
			}
			// TODO(RSDK-14284): bounds-check each point against the arm's joint limits before sending it to
			// hardware. `arm.CheckDesiredJointPositions` does a live `JointPositions` read per call, so
			// it cannot be used per point at this cadence; RDK's unexported `checkDesiredJointPositions`
			// is the check we want.
			step := mv.addPoint(p.Positions, p.Time)

			// The validator above guarantees the first point is the t=0 point. Its accelerations are the
			// only actionable content on it, and the xArm has no interface to command those, so skip it and
			// let the next point start the motion.
			if p.Time == 0 {
				continue
			}

			// The trajectory clock starts with the motion, so however long the second point takes to
			// reach us, across a batch boundary or behind a slow producer, none of that wait is charged
			// against the schedule.
			if anchor.IsZero() {
				anchor = time.Now()
			}

			intended := anchor.Add(prevTime)
			if err := x.sendJointStep(ctx, p.Positions, mo); err != nil {
				return err
			}
			mv.recordSend(sendRecord{step: step, received: received, intended: intended, sent: time.Now()})

			if !utils.SelectContextOrWait(ctx, time.Until(anchor.Add(p.Time))) {
				return ctx.Err()
			}
			prevTime = p.Time

		}
		// Acknowledge each wire batch. `Response` is empty today, but emitting one per batch exercises
		// the response path the BiDi design exists for. We watch `ctx` so a cancelled stream, where the
		// framework has stopped reading, cannot wedge us here.
		select {
		case responses <- arm.Response{}:
		case <-ctx.Done():
			return ctx.Err()
		}
	}
}

// streamLimits returns the per-joint velocity and acceleration bounds a streamed trajectory is
// checked against, scaled by tol so planner rounding just over a limit is not rejected.
func streamLimits(model referenceframe.Model, mo moveOptions, tol float64) (velLimits, accLimits []float64) {
	velLimits, accLimits, ok := referenceframe.TrajectoryLimits(model.DoF())
	if !ok {
		// The model carries no rate limits unless the config set a speed and acceleration, so
		// fall back to the ones this move would run at.
		dof := len(model.DoF())
		velLimits = slices.Repeat([]float64{mo.speed}, dof)
		accLimits = slices.Repeat([]float64{mo.acceleration}, dof)
	}
	for i := range velLimits {
		velLimits[i] *= tol
		accLimits[i] *= tol
	}
	return velLimits, accLimits
}

func checkJointConstraints(kind string, values, limits []float64) error {
	if values == nil {
		return nil
	}
	if len(values) != len(limits) {
		return fmt.Errorf("trajectory point has %d %s values but %d DoF", len(values), kind, len(limits))
	}
	for i, v := range values {
		if math.Abs(v) > limits[i] {
			return fmt.Errorf("joint %d %s %v exceeds limit %v", i, kind, v, limits[i])
		}
	}
	return nil
}

// trajectoryStreamValidator enforces the shape invariants a streamed trajectory must satisfy,
// checking one point at a time as it arrives. It holds only cross-point state, the running time and
// the joint count, and nothing xArm-specific, so it can move into RDK to be shared by every Go arm
// driver once RDK does this validation server-side (RSDK-14275). Keep it that way: validate here
// only what RDK itself would validate.
type trajectoryStreamValidator struct {
	seen     bool
	lastTime time.Duration
	dof      int
}

func newTrajectoryStreamValidator() *trajectoryStreamValidator {
	return &trajectoryStreamValidator{}
}

// validate checks a single point in stream order: the first point must be at time zero, every later
// point must be strictly later than its predecessor, all points must carry the same non-empty
// `Positions`, and any declared velocities and accelerations must lie within the given per-joint
// limits. These are the client's contractual obligations; we recheck them so a malformed stream
// is rejected before it can drive the arm.
func (v *trajectoryStreamValidator) validate(p arm.TrajectoryPoint, velLimits, accLimits []float64) error {
	if len(p.Positions) == 0 {
		return errors.New("trajectory point has no joint positions")
	}
	if !v.seen {
		if p.Time != 0 {
			return fmt.Errorf("first trajectory point must be at time zero, got %v", p.Time)
		}
		// A stream must begin from rest: the arm must already be stopped at the first point. If that
		// point carries `Constraints`, every entry in `Velocities` must be zero; a first point with no
		// `Constraints` has no velocity to check.
		if p.Constraints != nil {
			for i, vel := range p.Constraints.Velocities {
				if vel != 0 {
					return fmt.Errorf("first trajectory point must be at rest, but joint %d has velocity %v", i, vel)
				}
			}
		}
		v.seen = true
		v.dof = len(p.Positions)
		return nil
	}
	if p.Time <= v.lastTime {
		return fmt.Errorf("trajectory point times must strictly increase, got %v after %v", p.Time, v.lastTime)
	}
	if len(p.Positions) != v.dof {
		return fmt.Errorf("trajectory points must all have %d joint positions, got %d", v.dof, len(p.Positions))
	}
	if c := p.Constraints; c != nil {
		if err := checkJointConstraints("velocity", c.Velocities, velLimits); err != nil {
			return err
		}
		if err := checkJointConstraints("acceleration", c.Accelerations, accLimits); err != nil {
			return err
		}
	}
	v.lastTime = p.Time
	return nil
}

// createTrajGenSteps returns the generator's setpoints through positions and the per-joint
// speed and acceleration limits it was given.
func (x *xArm) createTrajGenSteps(
	ctx context.Context,
	curPos []referenceframe.Input,
	positions [][]referenceframe.Input,
) (steps [][]referenceframe.Input, speed, accel float64, err error) {
	nWaypoints := len(positions) + 1
	waypoints := make([]float64, 0, nWaypoints*x.dof)
	waypoints = append(waypoints, curPos...)
	for _, wp := range positions {
		waypoints = append(waypoints, wp...)
	}

	x.confLock.Lock()
	speed = x.speed
	accel = x.acceleration
	x.confLock.Unlock()

	velLimits := make([]float64, x.dof)
	accelLimits := make([]float64, x.dof)
	for i := range velLimits {
		velLimits[i] = speed
		accelLimits[i] = accel
	}

	x.logger.Debugf("calling trajectory generator with %d waypoints", nWaypoints)
	outMap, err := x.trajGen.Infer(ctx, ml.Tensors{
		"waypoints_rads": tensor.New(
			tensor.Of(tensor.Float64),
			tensor.WithShape(nWaypoints, x.dof),
			tensor.WithBacking(waypoints),
		),
		"velocity_limits_rads_per_sec": tensor.New(
			tensor.Of(tensor.Float64),
			tensor.WithShape(x.dof),
			tensor.WithBacking(velLimits),
		),
		"acceleration_limits_rads_per_sec2": tensor.New(
			tensor.Of(tensor.Float64),
			tensor.WithShape(x.dof),
			tensor.WithBacking(accelLimits),
		),
		"path_tolerance_delta_rads": tensor.New(
			tensor.Of(tensor.Float64),
			tensor.WithShape(1),
			tensor.WithBacking([]float64{*x.conf.TrajGen.PathToleranceDeltaRads}),
		),
		"path_colinearization_ratio": tensor.New(
			tensor.Of(tensor.Float64),
			tensor.WithShape(1),
			tensor.WithBacking([]float64{*x.conf.TrajGen.PathColinearizationRatio}),
		),
		"waypoint_deduplication_tolerance_rads": tensor.New(
			tensor.Of(tensor.Float64),
			tensor.WithShape(1),
			tensor.WithBacking([]float64{*x.conf.TrajGen.WaypointDeduplicationToleranceRads}),
		),
		"trajectory_sampling_freq_hz": tensor.New(
			tensor.Of(tensor.Int64),
			tensor.WithShape(1),
			tensor.WithBacking([]int64{int64(x.moveHZ)}),
		),
	})
	if err != nil {
		return nil, 0, 0, err
	}

	configsTensor, ok := outMap["configurations_rads"]
	if !ok {
		// Service returns an empty map when fewer than 2 distinct waypoints
		// remain after deduplication -- the arm is already at the goal.
		return nil, 0, 0, nil
	}
	configsData := configsTensor.Data().([]float64)
	nSamples := configsTensor.Shape()[0]
	x.logger.Debugf("trajectory generator produced %d samples", nSamples)
	steps = make([][]referenceframe.Input, nSamples)
	for i := range nSamples {
		step := make([]referenceframe.Input, x.dof)
		for j := range x.dof {
			step[j] = configsData[i*x.dof+j]
		}
		steps[i] = step
	}
	return steps, speed, accel, nil
}

func (x *xArm) clampMoveOptions(val, minVal, maxVal float64, name string) float64 {
	if val == 0 {
		return val
	}
	if val < minVal {
		x.logger.Warnf("invalid %s option %.2f: setting to minimum %.2f", name, val, minVal)
		return minVal
	}
	if val > maxVal {
		x.logger.Warnf("invalid %s option %.2f: setting to maximum %.2f", name, val, maxVal)
		return maxVal
	}
	return val
}

// Using the configured moveHz, joint speed, and joint acceleration, create the series of joint positions for the arm to follow,
// using a trapezoidal velocity profile to blend between waypoints to the extent possible.
func (x *xArm) createRawJointSteps(
	startInputs []referenceframe.Input,
	inputSteps [][]referenceframe.Input,
	mo moveOptions,
) (
	[][]float64, error) {
	// Generate list of joint positions to pass through
	// This is almost-calculus but not quite because it's explicitly discretized
	accelStep := mo.acceleration / mo.moveHZ
	interwaypointAccelStep := interwaypointAccel / mo.moveHZ

	from := startInputs

	// We want smooth acceleration/motion but there's no guarantee the provided inputs have continuous velocity signs
	floatMaxDiff := func(from, to []float64) float64 {
		maxVal := 0.
		for i, toInput := range to {
			diff := math.Abs(toInput - from[i])
			if diff > maxVal {
				maxVal = diff
			}
		}
		return maxVal
	}

	// Preprocess steps into step counts
	stepTotal := 0.
	displacementTotal := 0.

	for _, toInputs := range inputSteps {
		maxVal := floatMaxDiff(from, toInputs)
		displacementTotal += maxVal
		nSteps := (math.Abs(maxVal) / mo.speed) * mo.moveHZ
		stepTotal += nSteps
		from = toInputs
	}

	nominalAccelSteps := (mo.speed / mo.acceleration) * mo.moveHZ // This many steps to accelerate, and the same to decelerate
	if nominalAccelSteps > stepTotal*0.95 {
		nominalAccelSteps = 0.95 * math.Sqrt(displacementTotal/mo.acceleration) * mo.moveHZ
	}
	maxVel := (nominalAccelSteps / mo.moveHZ) * mo.acceleration

	inputStepsReversed := [][]referenceframe.Input{}
	for i := len(inputSteps) - 1; i >= 0; i-- {
		inputStepsReversed = append(inputStepsReversed, inputSteps[i])
	}
	inputStepsReversed = append(inputStepsReversed, startInputs)

	accelCurve := func(
		startInputs []referenceframe.Input,
		allInputSteps [][]referenceframe.Input,
		stopVel float64,
	) (int, [][]float64, error) {
		currSpeed := math.Min(accelStep, mo.speed)
		steps := [][]float64{}
		from = startInputs
		lastInputs := startInputs
		for i, toInputs := range allInputSteps {
			runningFrom := from

			for currDiff := floatMaxDiff(runningFrom, toInputs); currDiff > 1e-6; currDiff = floatMaxDiff(runningFrom, toInputs) {
				if currSpeed <= 0 {
					break
				}
				nSteps := (currDiff / currSpeed) * mo.moveHZ
				stepSize := 1.
				if nSteps <= 1 {
					if currDiff == 0 {
						break
					}
					stepSize = nSteps
				}
				nextInputs, err := x.model.Interpolate(lastInputs, toInputs, stepSize/nSteps)
				if err != nil {
					return 0, nil, err
				}
				runningFrom = nextInputs
				steps = append(steps, nextInputs)

				if currSpeed < mo.speed {
					currSpeed += accelStep * stepSize
					if currSpeed > mo.speed {
						currSpeed = mo.speed
					}
				} else {
					// If we reach max speed, accelerate at max for the remainder of the move
					accelStep = interwaypointAccelStep
				}

				if currSpeed >= stopVel-1e-6 {
					return i, steps, nil
				}

				lastInputs = nextInputs
			}
			lastInputs = toInputs
			from = toInputs
		}
		return len(allInputSteps), steps, nil
	}

	decelStart, decelSteps, err := accelCurve(inputStepsReversed[0], inputStepsReversed, maxVel)
	if err != nil {
		return nil, err
	}
	accelStop := len(inputSteps) - decelStart
	accelInputSteps := [][]referenceframe.Input{}
	for i, inputStep := range inputSteps {
		if i == accelStop {
			accelInputSteps = append(accelInputSteps, decelSteps[len(decelSteps)-1])
			break
		}
		accelInputSteps = append(accelInputSteps, inputStep)
	}
	_, accelSteps, err := accelCurve(startInputs, accelInputSteps, math.Inf(1))
	if err != nil {
		return nil, err
	}
	for i := len(decelSteps) - 2; i >= 0; i-- {
		accelSteps = append(accelSteps, decelSteps[i])
	}

	return accelSteps, nil
}

func (x *xArm) executeInputs(ctx context.Context, rawSteps [][]float64, mo moveOptions, mv *moveRecord) error {
	if err := x.start(ctx, mo.direct); err != nil {
		return err
	}
	period := time.Duration(1000000./mo.moveHZ) * time.Microsecond
	var firstSend time.Time
	// convenience for structuring and sending individual joint steps
	for stepIdx, step := range rawSteps {
		loopTimeStart := time.Now()
		if stepIdx == 0 {
			firstSend = loopTimeStart
		}

		if err := x.sendJointStep(ctx, step, mo); err != nil {
			return err
		}
		// Due times count from the first send, so a late step's lateness carries forward as on the arm.
		mv.recordSend(sendRecord{step: stepIdx, intended: firstSend.Add(time.Duration(stepIdx) * period), sent: time.Now()})

		if mo.waitAtEnd || (stepIdx+1) < len(rawSteps) {
			sleepTime := period - time.Since(loopTimeStart)
			if sleepTime < 0 {
				x.logger.Warnf("sleepTime is negative (%v) which means we aren't sending joints fast enough", sleepTime)
			}
			// `MoveJoints` API calls are async. The response is immediate. We guess how long to sleep
			// before issuing the next `MoveJoints` command.
			if !utils.SelectContextOrWait(ctx, sleepTime) {
				return ctx.Err()
			}
		}
	}

	if mo.waitAtEnd {
		return x.waitForMotionStop(ctx)
	}
	return ctx.Err()
}

// sendJointStep encodes one set of joint angles as a single servo, or point-to-point, command and
// sends it. The arm acknowledges immediately and then chases the target at up to `mo.speed` and
// `mo.acceleration`; the caller shapes the actual motion by how it spaces successive calls in time.
func (x *xArm) sendJointStep(ctx context.Context, step []float64, mo moveOptions) error {
	cName := "MoveJoints"
	if mo.direct {
		cName = "P2PJoint"
	}
	c := x.newCmd(regMap[cName])
	jFloatBytes := make([]byte, 4)
	for _, jRad := range step {
		binary.LittleEndian.PutUint32(jFloatBytes, math.Float32bits(float32(jRad)))
		c.params = append(c.params, jFloatBytes...)
	}
	// xarm 6 has 6 joints, but protocol needs 7- add 4 bytes for a blank 7th joint
	for dof := x.dof; dof < 7; dof++ {
		c.params = append(c.params, 0, 0, 0, 0)
	}

	// speed
	binary.LittleEndian.PutUint32(jFloatBytes, math.Float32bits(float32(mo.speed)))
	c.params = append(c.params, jFloatBytes...)
	// acceleration
	binary.LittleEndian.PutUint32(jFloatBytes, math.Float32bits(float32(mo.acceleration)))
	c.params = append(c.params, jFloatBytes...)
	// Motion Time - not used by the arm yet
	c.params = append(c.params, 0, 0, 0, 0)

	_, err := x.send(ctx, c, true)
	return err
}

// waitForMotionStop blocks until the arm reports it has stopped moving, polling its state register.
// Our per-step pacing only approximates the true move duration (it tends to run ~10% short by the
// end), so callers that must not return until the motion has actually finished wait it out here.
func (x *xArm) waitForMotionStop(ctx context.Context) error {
	for ctx.Err() == nil {
		stateCmd := x.newCmd(regMap["GetState"])
		resp, err := x.send(ctx, stateCmd, true)
		if err != nil {
			return fmt.Errorf("error getting state waiting for movement to stop: %w", err)
		}

		if resp.params[0] == 0x00 && resp.params[1] == 0x01 {
			// Still moving.
			time.Sleep(10 * time.Millisecond)
		} else {
			break
		}
	}

	return ctx.Err()
}

// EndPosition computes and returns the current cartesian position.
func (x *xArm) EndPosition(ctx context.Context, extra map[string]any) (spatialmath.Pose, error) {
	joints, err := x.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}
	return x.model.Transform(joints)
}

// MoveToPosition moves the arm to the specified cartesian position.
func (x *xArm) MoveToPosition(ctx context.Context, pos spatialmath.Pose, extra map[string]any) error {
	if x.motion == nil {
		return fmt.Errorf("xarm cannot do MoveToPosition without speficying a motion service")
	}

	_, err := x.motion.Move(
		ctx,
		motion.MoveReq{
			ComponentName: x.Name().Name,
			Destination:   referenceframe.NewPoseInFrame(fmt.Sprintf("%v_origin", x.Name().Name), pos),
		},
	)
	return err
}

// JointPositions returns the current positions of all joints.
func (x *xArm) JointPositions(ctx context.Context, extra map[string]any) ([]referenceframe.Input, error) {
	if err := x.checkReadyState(ctx, false); err != nil {
		return nil, err
	}

	c := x.newCmd(regMap["JointPos"])
	// With no argument, register 0x2A returns the *target* joint angles: while a stream or a move is
	// running they jump to each commanded setpoint rather than tracking the joints. Firmware 1.9.110
	// and later return the measured angles when the request carries a joint-states count of 1 (what
	// UFactory's SDK does for get_servo_angle(is_real=True)); the reply layout is the same.
	measured := supportsRealJointStates(x.detectedArm.firmwareVersion)
	c.params = jointPosParams(measured)
	if !measured {
		x.warnTargetJointsOnce.Do(func() {
			x.logger.Warnf("controller firmware %q predates 1.9.110: JointPositions reports target angles, not measured ones",
				x.detectedArm.firmwareVersion)
		})
	}

	jData, err := x.send(ctx, c, true)
	if err != nil {
		return nil, err
	}
	var radians []float64

	if jData.params == nil {
		return nil, errors.New("couldn't get joint positions")
	}
	// didn't return expected bytes: a state byte, then one float32 per joint
	if len(jData.params) < 1+x.dof*4 {
		return nil, fmt.Errorf("unexpected return getting joint positions, got %d want %d", len(jData.params), x.dof)
	}
	for i := 0; i < x.dof; i++ {
		idx := i*4 + 1
		radians = append(radians, float64(rutils.Float32FromBytesLE((jData.params[idx : idx+4]))))
	}
	return radians, nil
}

// Stop stops the xArm but also reinitializes the arm so it can take commands again.
func (x *xArm) Stop(ctx context.Context, extra map[string]any) error {
	ctx, done := x.opMgr.New(ctx)
	defer done()

	x.manualExit.cancel()

	if err := x.setMotionState(ctx, 3); err != nil {
		return err
	}

	return x.setupMotion(ctx, servoMotionMode)
}

// IsMoving returns whether the arm is moving.
func (x *xArm) IsMoving(ctx context.Context) (bool, error) {
	return x.opMgr.OpRunning(), nil
}

// setupGripper puts the gripper in the state a plain Fn700 position move expects. It writes
// nothing while gripperPositionReady holds.
//
// Touching the FnCxx control-mode block resets the gripper's Fn303 speed, so the control-mode
// clear is conditional and is followed by re-applying the configured speed. Clearing it on every
// gripper operation silently discards whatever `gripper_speed` the user asked for.
func (x *xArm) setupGripper(ctx context.Context) error {
	if x.gripperPositionReady.Load() {
		return nil
	}
	if x.gripperControlMode.Load() {
		if err := x.disableGripperControlMode(ctx); err != nil {
			return err
		}
		if err := x.restoreGripperSpeed(ctx); err != nil {
			return err
		}
	}
	if err := x.enableGripper(ctx); err != nil {
		return err
	}
	if err := x.setGripperMode(ctx, false); err != nil {
		return err
	}
	x.gripperPositionReady.Store(true)
	return nil
}

// disableGripperControlMode clears the FnC00 "Control Enable" register (0x0C00) set by the force-control
// block write. FnC00 enables that block-write control mode (speed+torque+position); when left enabled,
// subsequent standalone Fn700 position commands may not work reliably. See G2 manual section 4.1.7.
// Writing the block also resets Fn303, so callers that need the configured speed must restore it.
func (x *xArm) disableGripperControlMode(ctx context.Context) error {
	return x.writeGripperRegisters(ctx, gripperControlModeReg, []uint16{0})
}

// restoreGripperSpeed re-writes the last speed passed to setGripperSpeed. No-op if none was set,
// in which case the gripper keeps its own default.
func (x *xArm) restoreGripperSpeed(ctx context.Context) error {
	speed := x.gripperSpeed.Load()
	if speed == 0 {
		return nil
	}
	return x.setGripperSpeed(ctx, uint16(speed)) //nolint:gosec
}

// gripperPreamble routes through gripperConn so that gripper-bus traffic
// uses the dedicated port-503 socket when available. If port 503 wasn't
// reachable at boot, gripperConn aliases cmdConn and behavior collapses to
// the shared-socket case.
func (x *xArm) gripperPreamble(write bool) cmd {
	c := x.gripperConn.newCmd(regMap["GripperControl"])
	c.params = append(c.params, 0x09) // host id
	c.params = append(c.params, 0x08) // gripper id
	if write {
		c.params = append(c.params, 0x10)
	} else {
		c.params = append(c.params, 0x03)
	}
	return c
}

// gripperSend mirrors x.send but routes through gripperConn. checkError is
// always true on this path — gripper Modbus failures should surface, never
// be swallowed silently.
func (x *xArm) gripperSend(ctx context.Context, c cmd) (cmd, error) {
	if x.closed.Load() {
		return cmd{}, errors.New("closed")
	}
	res, err := x.gripperConn.send(ctx, c, true)
	// A cancelled exchange keeps readiness: streamed moves cancel each other constantly, and
	// paying for setup after each one stalls the jaws. An exchange cut short by I/O resets the
	// connection, which clears it anyway.
	if err != nil && ctx.Err() == nil {
		x.gripperPositionReady.Store(false)
	}
	return res, err
}

// Gripper-bus registers.
const (
	gripperSpeedReg       uint16 = 0x0303 // Fn303 position-mode speed
	gripperControlModeReg uint16 = 0x0C00 // FnC00, first word of the force-control block
	gripperEnableReg      uint16 = 0x0100
	gripperResetErrorReg  uint16 = 0x0109
	gripperModeReg        uint16 = 0x0101
	gripperTargetPosReg   uint16 = 0x0700
	gripperCurrentPosReg  uint16 = 0x0702
)

// writeGripperRegisters writes consecutive holding registers over the gripper
// bus.
//
// The cached values the arm keeps — gripperControlMode, gripperSpeed and
// gripperPositionReady — are updated here rather than by callers.
func (x *xArm) writeGripperRegisters(ctx context.Context, addr uint16, values []uint16) error {
	if len(values) == 0 || len(values) > 127 {
		return fmt.Errorf("gripper register 0x%04X write: bad value count %d", addr, len(values))
	}

	c := x.gripperPreamble(true)
	c.params = binary.BigEndian.AppendUint16(c.params, addr)
	c.params = binary.BigEndian.AppendUint16(c.params, uint16(len(values))) //nolint:gosec // bounded by the caller.
	c.params = append(c.params, byte(2*len(values)))                        //nolint:gosec // len is bounded by the caller
	for _, v := range values {
		c.params = binary.BigEndian.AppendUint16(c.params, v)
	}

	x.logger.Debugf("writeGripperRegisters 0x%04X <- %v", addr, values)

	first := values[0]
	if addr == gripperControlModeReg && first != 0 {
		x.gripperControlMode.Store(true)
	}
	if leavesPositionMode(addr, first) {
		x.gripperPositionReady.Store(false)
	}
	if _, err := x.gripperSend(ctx, c); err != nil {
		return err
	}
	if addr == gripperControlModeReg && first == 0 {
		x.gripperControlMode.Store(false)
	}
	if addr == gripperSpeedReg {
		x.gripperSpeed.Store(uint32(first))
	}
	return nil
}

// leavesPositionMode reports whether a write whose first value is first may leave the gripper
// disabled, out of position mode, or in the FnCxx control mode.
func leavesPositionMode(addr, first uint16) bool {
	switch addr {
	case gripperControlModeReg, gripperModeReg:
		return first != 0
	case gripperEnableReg:
		return first == 0
	case gripperResetErrorReg:
		return true
	}
	return false
}

// resetGripperError clears the gripper's latched error, which leaves it
// disabled, and enables it again. It is the SDK's clean_gripper_error followed
// by set_gripper_enable.
func (x *xArm) resetGripperError(ctx context.Context) error {
	if err := x.writeGripperRegisters(ctx, gripperResetErrorReg, []uint16{1}); err != nil {
		return err
	}
	return x.enableGripper(ctx)
}

func (x *xArm) enableGripper(ctx context.Context) error {
	return x.writeGripperRegisters(ctx, gripperEnableReg, []uint16{1})
}

func (x *xArm) setGripperMode(ctx context.Context, speed bool) error {
	mode := uint16(0)
	if speed {
		mode = 1
	}
	return x.writeGripperRegisters(ctx, gripperModeReg, []uint16{mode})
}

func (x *xArm) setGripperPosition(ctx context.Context, position uint32) error {
	return x.writeGripperRegisters(ctx, gripperTargetPosReg,
		[]uint16{uint16(position >> 16), uint16(position & 0xFFFF)})
}

func (x *xArm) setGripperSpeed(ctx context.Context, speed uint16) error {
	return x.writeGripperRegisters(ctx, gripperSpeedReg, []uint16{speed})
}

func (x *xArm) getGripperSpeed(ctx context.Context) (uint16, error) {
	r, err := x.readGripperRegisters(ctx, gripperSpeedReg, 1)
	if err != nil {
		return 0, err
	}
	if r.exception != 0 {
		return 0, fmt.Errorf("gripper speed read rejected with Modbus exception 0x%02X (%v)", r.exception, r.params)
	}
	w := r.words()
	if len(w) != 1 {
		return 0, fmt.Errorf("unexpected length for getGripperSpeed response: %d %v", len(r.params), r.params)
	}
	return w[0], nil
}

// Standard-gripper status register (0x0000).
const standardGripperStatusReg uint16 = 0x0000

// gripperErrorReg holds the gripper's error code; 0 means no error.
const gripperErrorReg uint16 = 0x000F

// gripperReadHeaderLen is the number of bytes ahead of the register payload in a
// gripper-bus read response:
// On a Modbus exception the function code comes back with its high bit set
// (0x03 -> 0x83) and the byte-count slot carries the exception code instead.
const gripperReadHeaderLen = 5

// gripperRegRead is a decoded gripper-bus register read. A non-zero exception
// means the gripper refused the address; 0x02 ("illegal data address").
type gripperRegRead struct {
	params    []byte // the whole raw response, kept for logging
	exception byte
	data      []byte
}

// readGripperRegisters reads count consecutive holding registers starting at
// addr over the gripper bus.
func (x *xArm) readGripperRegisters(ctx context.Context, addr, count uint16) (gripperRegRead, error) {
	c := x.gripperPreamble(false)
	c.params = binary.BigEndian.AppendUint16(c.params, addr)
	c.params = binary.BigEndian.AppendUint16(c.params, count)
	res, err := x.gripperSend(ctx, c)
	if err != nil {
		return gripperRegRead{}, err
	}
	return decodeGripperRegRead(addr, count, res.params)
}

// decodeGripperRegRead splits a gripper-bus read response into an exception code
// or a register payload.
func decodeGripperRegRead(addr, count uint16, params []byte) (gripperRegRead, error) {
	r := gripperRegRead{params: params}

	if len(params) < gripperReadHeaderLen {
		return r, fmt.Errorf("gripper register 0x%04X read: response too short: got %d, want at least %d (%v)",
			addr, len(params), gripperReadHeaderLen, params)
	}
	if params[3]&0x80 != 0 {
		r.exception = params[4]
		return r, nil
	}

	byteCount := int(params[4])
	if want := int(2 * count); byteCount != want {
		return r, fmt.Errorf("gripper register 0x%04X read: byte count %d, want %d (%v)", addr, byteCount, want, params)
	}
	if len(params) < gripperReadHeaderLen+byteCount {
		return r, fmt.Errorf("gripper register 0x%04X read: truncated, got %d bytes, want %d (%v)",
			addr, len(params), gripperReadHeaderLen+byteCount, params)
	}
	r.data = params[gripperReadHeaderLen : gripperReadHeaderLen+byteCount]
	return r, nil
}

// words decodes the payload as big-endian 16-bit registers.
func (r gripperRegRead) words() []uint16 {
	out := make([]uint16, 0, len(r.data)/2)
	for i := 0; i+1 < len(r.data); i += 2 {
		out = append(out, binary.BigEndian.Uint16(r.data[i:i+2]))
	}
	return out
}

// Low two bits of the gripper status register.
const (
	gripperStateMask     uint16 = 0x03
	gripperStateStop     uint16 = 0
	gripperStateMotion   uint16 = 1
	gripperStateDetected uint16 = 2
	gripperStateFault    uint16 = 3
)

// waitForGripper polls gripper position until it reaches goal (within 6),
// stalls (no movement >1 for >stall), or 10s elapses as an overall backstop.
// Caller controls the stall window: a long stall (e.g. 1s) confirms the gripper
// really stopped; a short stall (e.g. 200ms) returns quickly for callers that
// expect immediate resistance like squeeze loops.
func (x *xArm) waitForGripper(ctx context.Context, goal int, stall time.Duration) error {
	const pollInterval = 30
	const overallTimeout = 10 * time.Second
	stallMs := int(stall / time.Millisecond)
	start := time.Now()
	old := -1
	msSinceStuck := -1

	for {
		time.Sleep(time.Duration(pollInterval) * time.Millisecond)

		pos32, err := x.getGripperPosition(ctx)
		if err != nil {
			return err
		}
		pos := int(pos32)

		if math.Abs(float64(pos-goal)) <= 6 {
			return nil
		}

		if old >= 0 && math.Abs(float64(pos-old)) <= 1 {
			msSinceStuck += pollInterval
			if msSinceStuck > stallMs {
				return nil
			}
		} else {
			msSinceStuck = 0
		}
		old = pos

		if time.Since(start) > overallTimeout {
			return nil
		}
	}
}

func (x *xArm) getGripperPosition(ctx context.Context) (int32, error) {
	r, err := x.readGripperRegisters(ctx, gripperCurrentPosReg, 2)
	if err != nil {
		return 0, err
	}
	if r.exception != 0 {
		return 0, fmt.Errorf("gripper position read rejected with Modbus exception 0x%02X (%v)", r.exception, r.params)
	}
	w := r.words()
	if len(w) != 2 {
		return 0, fmt.Errorf("weird length for getGripperPosition response: %d %v", len(r.params), r.params)
	}
	return int32(uint32(w[0])<<16 | uint32(w[1])), nil //nolint:gosec
}

// vacuumStateFromResponse decodes "object picked" from a DIGITAL_IN (0x0A14)
// response. The picked bit follows the xArm SDK's get_tgpio_digital mapping:
// v1 uses input pin 0 -> value[1] -> word bit 0 (mask 0x01); v2 uses input pin 3,
// which the SDK maps to value[3] -> word bit 2 (mask 0x04), not bit 3. params[4]
// is the low byte of that input word.
func vacuumStateFromResponse(params []byte, ct connectionType) (bool, error) {
	if len(params) != 5 {
		return false, fmt.Errorf("weird length for getVacuumStatus response: %d %v", len(params), params)
	}
	mask := byte(0x01)
	if ct == connectionContact {
		mask = 0x04
	}
	return params[4]&mask != 0, nil
}

// vacuumPumpOnFromResponse decodes DIGITAL_OUT (0x0A18); user pins 0,1,3,4 map to bits 0-3.
func vacuumPumpOnFromResponse(params []byte, ct connectionType) (bool, error) {
	if len(params) != 5 {
		return false, fmt.Errorf("unexpected length for vacuum output readback: %d %v", len(params), params)
	}
	onMask, offMask := byte(0x01), byte(0x02)
	if ct == connectionContact {
		onMask, offMask = 0x04, 0x08
	}
	return params[4]&onMask != 0 && params[4]&offMask == 0, nil
}

// getVacuumStatus gates the seal sensor on the pump being on, since the sensor
// can read high with the pump off (as the SDK's check_on does).
func (x *xArm) getVacuumStatus(ctx context.Context, ct connectionType) (bool, error) {
	out := x.newCmd(regMap["VacuumState"])
	out.params = append(out.params, 0x09, 0x0A, 0x18)
	outRes, err := x.send(ctx, out, true)
	if err != nil {
		return false, err
	}
	on, err := vacuumPumpOnFromResponse(outRes.params, ct)
	if err != nil || !on {
		return false, err
	}

	c := x.newCmd(regMap["VacuumState"])
	c.params = append(c.params, 0x09, 0x0A, 0x14)
	res, err := x.send(ctx, c, true)
	if err != nil {
		return false, err
	}
	return vacuumStateFromResponse(res.params, ct)
}

// This is the host ID and gripper address which should be appended to each command.
func (x *xArm) vacuumPreamble() cmd {
	c := x.newCmd(regMap["VacuumControl"])

	c.params = append(c.params, 0x09) // host ID
	c.params = append(c.params, 0x0A) // vacuum ID
	c.params = append(c.params, 0x15)
	return c
}

// tgpioCoreBits mirrors the xArm SDK tgpio_set_digital core-pin bit table.
// Keyed by core pin (userPin+1).
var tgpioCoreBits = map[int]struct{ mask, val uint16 }{
	1: {0x0100, 0x0001},
	2: {0x0200, 0x0002},
	3: {0x1000, 0x0010},
	4: {0x0400, 0x0004},
	5: {0x0800, 0x0008},
}

// tgpioWord builds the 16-bit mask|value word for a TGPIO digital-out write.
func tgpioWord(userPin int, value bool) uint16 {
	b := tgpioCoreBits[userPin+1]
	w := b.mask
	if value {
		w |= b.val
	}
	return w
}

// tgpioDigitalParams builds the params appended after the VacuumControl register
// byte: [bid=0x09][addr 0x0A,0x15][LE-fp32(word)].
func tgpioDigitalParams(userPin int, value bool) []byte {
	arg := make([]byte, 4)
	binary.LittleEndian.PutUint32(arg, math.Float32bits(float32(tgpioWord(userPin, value))))
	return append([]byte{0x09, 0x0A, 0x15}, arg...)
}

// sendTgpioDigital drives one TGPIO digital output (user pin) high/low.
func (x *xArm) sendTgpioDigital(ctx context.Context, userPin int, value bool) error {
	c := x.newCmd(regMap["VacuumControl"])
	c.params = append(c.params, tgpioDigitalParams(userPin, value)...)
	_, err := x.send(ctx, c, true)
	return err
}

// setVacuum drives the two vacuum pins: ON = pins[0] high & pins[1] low; OFF inverts.
func (x *xArm) setVacuum(ctx context.Context, ct connectionType, on bool) error {
	pins := vacuumPins(ct)
	if err := x.sendTgpioDigital(ctx, pins[0], on); err != nil {
		return err
	}
	return x.sendTgpioDigital(ctx, pins[1], !on)
}

// Grab maps to open in ufactory.
func (x *xArm) grabVacuum(ctx context.Context, ct connectionType) error {
	return x.setVacuum(ctx, ct, true)
}

func (x *xArm) makeIoControlParamenterCmd(word float32) cmd {
	arg := make([]byte, 4)
	binary.LittleEndian.PutUint32(arg, math.Float32bits(word))
	c := x.vacuumPreamble()
	c.params = append(c.params, arg...)
	return c
}

func (x *xArm) liteGripperAction(ctx context.Context, action string) (map[string]any, error) {
	// Lite6 dual-finger gripper is driven by two TGPIO output pins on the tool
	// board (0x0A15 DIGITAL_OUT)
	//   open  = IO0=1, IO1=0  →  writes 0x0101 then 0x0200, last write 0x0200
	//   close = IO0=0, IO1=1  →  writes 0x0100 then 0x0202, last write 0x0202
	//   stop  = IO0=0, IO1=0  →  writes 0x0100 then 0x0200, last write 0x0200
	var err error
	switch action {
	case gripperLiteActionOpen:
		if _, err = x.send(ctx, x.makeIoControlParamenterCmd(ioControlParameterWord1High), true); err != nil {
			return nil, err
		}
		if _, err = x.send(ctx, x.makeIoControlParamenterCmd(ioControlParameterWord2Low), true); err != nil {
			return nil, err
		}
		return map[string]any{}, nil
	case gripperLiteActionClose:
		if _, err = x.send(ctx, x.makeIoControlParamenterCmd(ioControlParameterWord1Low), true); err != nil {
			return nil, err
		}
		if _, err = x.send(ctx, x.makeIoControlParamenterCmd(ioControlParameterWord2High), true); err != nil {
			return nil, err
		}
		return map[string]any{}, nil
	case gripperLiteActionStop:
		if _, err = x.send(ctx, x.makeIoControlParamenterCmd(ioControlParameterWord1Low), true); err != nil {
			return nil, err
		}
		if _, err = x.send(ctx, x.makeIoControlParamenterCmd(ioControlParameterWord2Low), true); err != nil {
			return nil, err
		}
		return map[string]any{}, nil
	case gripperLiteActionIsClosed:
		c := x.newCmd(regMap["VacuumState"])
		c.params = append(c.params, 0x09, 0x0A, 0x15)
		res, err := x.send(ctx, c, true)
		if err != nil {
			return nil, err
		}
		if len(res.params) != 5 {
			return nil, fmt.Errorf("DIGITAL_OUT read returned %d bytes, want 5 (raw %v)", len(res.params), res.params)
		}
		// Response payload after state byte is [pad, pad, hi, lo]; the last
		// two bytes are the 16-bit register value in big-endian.
		word := binary.BigEndian.Uint16(res.params[3:5])
		isHolding := word == isHoldingWord
		return map[string]any{gripperLiteActionIsClosed: isHolding}, nil
	}

	return nil, fmt.Errorf("gripper lite action %s is not supported", action)
}

// Close maps to open in ufactory.
func (x *xArm) openVacuum(ctx context.Context, ct connectionType) error {
	return x.setVacuum(ctx, ct, false)
}

func (x *xArm) getLoad(ctx context.Context) ([]float64, error) {
	c := x.newCmd(regMap["CurrentTorque"])
	// ~ c.params = append(c.params, 0x01)
	loadData, err := x.send(ctx, c, true)
	if err != nil {
		return []float64{}, err
	}
	var loads []float64
	for i := 0; i < x.dof; i++ {
		idx := i*4 + 1
		loads = append(loads, float64(rutils.Float32FromBytesLE((loadData.params[idx : idx+4]))))
	}

	return loads, nil
}

// parseFTSensorData parses FTSensorData (0xC8): params[0] is a status byte, then six
// little-endian float32 values at offset i*4+1.
func parseFTSensorData(params []byte) ([]float64, error) {
	need := 1 + ftSensorValueCount*4
	if len(params) < need {
		return nil, fmt.Errorf("unexpected F/T sensor response length, got %d want >= %d", len(params), need)
	}
	vals := make([]float64, 0, ftSensorValueCount)
	for i := range ftSensorValueCount {
		idx := i*4 + 1
		vals = append(vals, float64(rutils.Float32FromBytesLE(params[idx:idx+4])))
	}
	return vals, nil
}

func (x *xArm) getFTSensorData(ctx context.Context) ([]float64, error) {
	c := x.newCmd(regMap["FTSensorData"])
	resp, err := x.send(ctx, c, true)
	if err != nil {
		return nil, err
	}
	return parseFTSensorData(resp.params)
}

func (x *xArm) setFTSensorZero(ctx context.Context) error {
	c := x.newCmd(regMap["FTSensorZero"])
	_, err := x.send(ctx, c, true)
	return err
}

// setFTSensorEnable starts or stops F/T sampling (0xC9).
//
// Disabling is a real off switch, not just a mute: the controller stops reading
// the sensor over the bus entirely and zeroes the sample buffers, so while it is
// off the overload thresholds are never evaluated and neither the overload
// (0x35) nor the internal-error (0x32) fault can be raised. That makes it usable
// to deliberately push a tool past the sensor's trip point - at the cost of
// losing the controller's protection of the sensor hardware for that window.
//
// Note the controller puts itself in state 5 (not motion-ready) on either value,
// the same as any other parameter change. The motion paths re-assert state 0 via
// checkReadyState, but a caller that toggles the sensor and then expects the arm
// to move immediately should not assume it is still in state 0.
func (x *xArm) setFTSensorEnable(ctx context.Context, enable bool) error {
	c := x.newCmd(regMap["FTSensorEnable"])
	var enByte byte
	if enable {
		enByte = 1
	}
	c.params = append(c.params, enByte)
	_, err := x.send(ctx, c, true)
	x.markStateWrite()
	if err != nil {
		return err
	}
	// Track the intent so a cleared F/T fault restarts sampling only if sampling
	// was meant to be on - a deliberate disable must not be undone by a clear.
	x.ftEnabled.Store(enable)
	return nil
}

// restoreFTSensor restarts F/T sampling after an F/T fault has just been cleared.
//
// On an overload (0x35) or a repeated internal sensor error (0x32) the controller
// runs its stop-FT path, which clears the sensor's sampling-enabled flag.
// ClearError resets the error code but not that flag, so without this the force
// stream stays dead for good - and silently, because the error that would have
// explained it was just cleared.
//
// Best-effort by design: the overload check re-runs on every control cycle, so a
// tool that is still loaded re-trips the fault on the first sample after the
// enable. That is a condition only the operator can fix, so report it as a log
// line rather than failing the caller's motion command, and rate-limit the retry
// so a stuck-overloaded sensor is not re-enabled on every single command.
func (x *xArm) restoreFTSensor(ctx context.Context, clearedCode byte) {
	if clearedCode != errCodeFTOverload && clearedCode != errCodeFTRead {
		return
	}
	if !x.ftEnabled.Load() {
		// Sampling was never turned on, so there is nothing to put back.
		return
	}

	now := time.Now().UnixNano()
	last := x.ftRestoreNano.Load()
	if now-last < ftRestoreCooldown.Nanoseconds() || !x.ftRestoreNano.CompareAndSwap(last, now) {
		x.logger.Debugf("cleared F/T fault 0x%02x; skipping re-enable, within cooldown", clearedCode)
		return
	}

	if err := x.setFTSensorEnable(ctx, true); err != nil {
		x.logger.Warnf("cleared F/T fault 0x%02x but could not restart sampling; "+
			"the tool may still be loaded past the sensor limit: %v", clearedCode, err)
		return
	}
	x.logger.Infof("cleared F/T fault 0x%02x and restarted F/T sampling", clearedCode)
}

// encodeTCPPayload packs SetLoadParam's arguments as four little-endian float32
// values: mass in kg, then the center of gravity in mm in the tool frame.
func encodeTCPPayload(p tcpPayload) []byte {
	vals := []float64{p.MassKg, p.CenterOfGravityMM.X, p.CenterOfGravityMM.Y, p.CenterOfGravityMM.Z}
	out := make([]byte, 0, 4*len(vals))
	for _, v := range vals {
		out = binary.LittleEndian.AppendUint32(out, math.Float32bits(float32(v)))
	}
	return out
}

// setTCPPayload sets the end-effector payload the controller uses for gravity
// compensation and collision detection. The controller queues it like a motion
// command, so it only runs while the arm is in motion state 0. It is not saved
// to the controller's config and is lost on controller reboot.
func (x *xArm) setTCPPayload(ctx context.Context, p tcpPayload) error {
	c := x.newCmd(regMap["SetLoadParam"])
	c.params = encodeTCPPayload(p)
	if _, err := x.send(ctx, c, true); err != nil {
		return fmt.Errorf("failed to set TCP payload: %w", err)
	}
	// A mode change can discard queued commands, so let it drain before the
	// caller switches modes.
	if err := x.waitForMotionStop(ctx); err != nil {
		return err
	}
	x.logger.Infof("TCP payload set: mass=%.3fkg center_of_gravity=(%.1f, %.1f, %.1f)mm",
		p.MassKg, p.CenterOfGravityMM.X, p.CenterOfGravityMM.Y, p.CenterOfGravityMM.Z)
	return nil
}

func (x *xArm) setCollisionDetectionSensitivity(ctx context.Context, sensitivity int) error {
	c := x.newCmd(regMap["Sensitivity"])
	c.params = append(c.params, byte(sensitivity)) //nolint:gosec // bounded to valid sensitivity range
	_, err := x.send(ctx, c, true)
	// Like any parameter change, this drops the controller out of state 0.
	x.markStateWrite()
	return err
}

// minRealJointStatesFirmware is the first controller firmware whose JointPos register (0x2A) returns
// measured joint angles when asked with a joint-states count (UFactory SDK: version_is_ge(1, 9, 110)).
var minRealJointStatesFirmware = [3]int{1, 9, 110}

// supportsRealJointStates reports whether firmware "major.minor.patch" can return measured joint
// angles. An unknown or unparsable version keeps the old target-angle read.
func supportsRealJointStates(firmware string) bool {
	parts := strings.Split(firmware, ".")
	if len(parts) != 3 {
		return false
	}
	var v [3]int
	for i, p := range parts {
		n, err := strconv.Atoi(p)
		if err != nil {
			return false
		}
		v[i] = n
	}
	for i := range v {
		if v[i] != minRealJointStatesFirmware[i] {
			return v[i] > minRealJointStatesFirmware[i]
		}
	}
	return true
}

// jointPosParams is the JointPos request payload: none for target angles, a joint-states count of 1
// (positions only) for measured ones.
func jointPosParams(measured bool) []byte {
	if measured {
		return []byte{1}
	}
	return nil
}
