package arm

import (
	"context"
	"fmt"
	"math"
	"time"

	"go.viam.com/utils"
)

const (
	// arrivedToleranceRad is how close every measured joint must be to the last setpoint to count as there.
	arrivedToleranceRad = 0.001
	// stillToleranceRad is the most any joint may move between two polls for the arm to count as still.
	stillToleranceRad = 0.0002
	// stillPolls is how many consecutive still polls mean the arm has stopped short of the setpoint,
	// as it does when it presses against something.
	stillPolls  = 5
	arrivalPoll = 10 * time.Millisecond
	// arrivalTimeout bounds the wait: an arm still moving this long after its last setpoint has a fault.
	arrivalTimeout = 5 * time.Second
)

// waitForArrival blocks until the arm has finished chasing target, the last servo-mode setpoint sent:
// until every measured joint is within arrivedToleranceRad of it, or the joints have stopped moving
// short of it. It fails if neither happens within arrivalTimeout. The setpoint pacing ends before the
// arm does, and the controller's state register does not report servo-mode motion, so the measured
// joints are the only signal that the arm is done.
// On firmware that reports target angles (see supportsRealJointStates) the first read already
// matches target and this returns at once.
func (x *xArm) waitForArrival(ctx context.Context, target []float64) error {
	ctx, cancel := context.WithTimeout(ctx, arrivalTimeout)
	defer cancel()
	if err := awaitArrival(ctx, target, func(ctx context.Context) ([]float64, error) {
		return x.JointPositions(ctx, nil)
	}, arrivalPoll); err != nil {
		return fmt.Errorf("waiting for the arm to reach its last setpoint: %w", err)
	}
	return nil
}

func awaitArrival(
	ctx context.Context,
	target []float64,
	read func(context.Context) ([]float64, error),
	poll time.Duration,
) error {
	var prev []float64
	still := 0
	for {
		now, err := read(ctx)
		if err != nil {
			return err
		}
		if maxJointDelta(now, target) <= arrivedToleranceRad {
			return nil
		}
		if prev != nil && maxJointDelta(now, prev) <= stillToleranceRad {
			still++
			if still >= stillPolls {
				return nil
			}
		} else {
			still = 0
		}
		prev = now
		if !utils.SelectContextOrWait(ctx, poll) {
			return ctx.Err()
		}
	}
}

func maxJointDelta(a, b []float64) float64 {
	var m float64
	for i := range min(len(a), len(b)) {
		m = math.Max(m, math.Abs(a[i]-b[i]))
	}
	return m
}
