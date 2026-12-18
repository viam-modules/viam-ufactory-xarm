package arm

import (
	"context"
	"errors"
	"testing"
	"time"

	"go.viam.com/test"
)

func replayReads(reads ...[]float64) (func(context.Context) ([]float64, error), *int) {
	n := 0
	return func(context.Context) ([]float64, error) {
		r := reads[min(n, len(reads)-1)]
		n++
		return r, nil
	}, &n
}

func TestAwaitArrival(t *testing.T) {
	target := []float64{-0.845, -0.417}
	cases := []struct {
		name      string
		reads     [][]float64
		wantReads int
	}{
		{
			name:      "already there",
			reads:     [][]float64{{-0.8455, -0.417}},
			wantReads: 1,
		},
		{
			// the Dec 10 Cappuccina failure: the pacing ended with the arm ~97% along the move
			name: "still catching up",
			reads: [][]float64{
				{-0.811, -0.418},
				{-0.830, -0.417},
				{-0.842, -0.417},
				{-0.8449, -0.417},
			},
			wantReads: 4,
		},
		{
			name: "stopped short against an obstacle",
			reads: [][]float64{
				{-0.80, -0.417},
				{-0.82, -0.417},
				{-0.8201, -0.417},
				{-0.8202, -0.417},
				{-0.8201, -0.417},
				{-0.8202, -0.417},
				{-0.8201, -0.417},
			},
			wantReads: 7,
		},
		{
			name: "a slow poll does not count as still",
			reads: [][]float64{
				{-0.80, -0.417},
				{-0.8001, -0.417},
				{-0.8002, -0.417},
				{-0.81, -0.417},
				{-0.845, -0.417},
			},
			wantReads: 5,
		},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			read, n := replayReads(tc.reads...)
			err := awaitArrival(context.Background(), target, read, time.Microsecond)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, *n, test.ShouldEqual, tc.wantReads)
		})
	}
}

func TestAwaitArrivalReadError(t *testing.T) {
	boom := errors.New("boom")
	err := awaitArrival(context.Background(), []float64{0}, func(context.Context) ([]float64, error) {
		return nil, boom
	}, time.Microsecond)
	test.That(t, errors.Is(err, boom), test.ShouldBeTrue)
}

func TestAwaitArrivalCancelled(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	moving := 0.0
	err := awaitArrival(ctx, []float64{1}, func(context.Context) ([]float64, error) {
		moving += 0.01
		if moving > 0.05 {
			cancel()
		}
		return []float64{moving}, nil
	}, time.Microsecond)
	test.That(t, errors.Is(err, context.Canceled), test.ShouldBeTrue)
}
