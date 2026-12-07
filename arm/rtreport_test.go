package arm

import (
	"context"
	"encoding/binary"
	"math"
	"net"
	"os"
	"slices"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

// rtPacketLength is the real-time report size current firmware sends.
const rtPacketLength = 784

// buildRT returns a real-time report packet whose joint arrays hold distinct
// values: joint j of the array at offset off is off + j/10.
func buildRT(ts uint64, state, mode byte, cmdNum uint16) []byte {
	pkt := make([]byte, rtPacketLength)
	binary.BigEndian.PutUint32(pkt, rtPacketLength)
	binary.BigEndian.PutUint64(pkt[rtOffsetTimestamp:], ts)
	pkt[rtOffsetStateMode] = mode<<4 | state
	binary.BigEndian.PutUint16(pkt[rtOffsetCmdNum:], cmdNum)
	for _, off := range []int{
		rtOffsetTargetPos, rtOffsetTargetVel, rtOffsetTargetAcc,
		rtOffsetActualPos, rtOffsetActualVel, rtOffsetActualAcc,
		rtOffsetCurrent, rtOffsetTorque,
	} {
		for j := range rtJoints {
			binary.LittleEndian.PutUint32(pkt[off+4*j:], math.Float32bits(rtTestValue(off, j)))
		}
	}
	return pkt
}

func rtTestValue(off, joint int) float32 {
	return float32(off) + float32(joint)/10
}

func TestDecodeRT(t *testing.T) {
	t.Run("decodes every field", func(t *testing.T) {
		var s rtSample
		test.That(t, decodeRT(buildRT(123456789, 1, 1, 7), &s), test.ShouldBeNil)
		test.That(t, s.ControllerUS, test.ShouldEqual, 123456789)
		test.That(t, s.State, test.ShouldEqual, 1)
		test.That(t, s.Mode, test.ShouldEqual, 1)
		test.That(t, s.CmdNum, test.ShouldEqual, 7)
		for _, c := range []struct {
			off int
			got [rtJoints]float32
		}{
			{rtOffsetTargetPos, s.TargetPos}, {rtOffsetTargetVel, s.TargetVel}, {rtOffsetTargetAcc, s.TargetAcc},
			{rtOffsetActualPos, s.ActualPos}, {rtOffsetActualVel, s.ActualVel}, {rtOffsetActualAcc, s.ActualAcc},
			{rtOffsetCurrent, s.Current}, {rtOffsetTorque, s.Torque},
		} {
			for j := range rtJoints {
				test.That(t, c.got[j], test.ShouldEqual, rtTestValue(c.off, j))
			}
		}
	})

	t.Run("accepts the shortest packet that holds the joint arrays", func(t *testing.T) {
		var s rtSample
		pkt := buildRT(1, 0, 0, 0)[:rtMinLength]
		test.That(t, decodeRT(pkt, &s), test.ShouldBeNil)
		test.That(t, s.Torque[rtJoints-1], test.ShouldEqual, rtTestValue(rtOffsetTorque, rtJoints-1))
	})

	t.Run("too short", func(t *testing.T) {
		var s rtSample
		test.That(t, decodeRT(buildRT(1, 0, 0, 0)[:rtMinLength-1], &s), test.ShouldNotBeNil)
	})

	t.Run("out-of-range state or mode", func(t *testing.T) {
		var s rtSample
		test.That(t, decodeRT(buildRT(1, 10, 0, 0), &s), test.ShouldNotBeNil)
		test.That(t, decodeRT(buildRT(1, 0, 12, 0), &s), test.ShouldNotBeNil)
	})

	t.Run("does not allocate", func(t *testing.T) {
		pkt := buildRT(1, 1, 1, 0)
		var s rtSample
		allocs := testing.AllocsPerRun(100, func() {
			if err := decodeRT(pkt, &s); err != nil {
				t.Fatal(err)
			}
		})
		test.That(t, allocs, test.ShouldEqual, 0)
	})
}

func receiveRT(t *testing.T, ch <-chan rtSample, n int) []uint64 {
	t.Helper()
	var got []uint64
	timeout := time.After(2 * time.Second)
	for len(got) < n {
		select {
		case s := <-ch:
			test.That(t, s.HostRecv.IsZero(), test.ShouldBeFalse)
			got = append(got, s.ControllerUS)
		case <-timeout:
			t.Fatalf("received %d samples, want %d: %v", len(got), n, got)
		}
	}
	return got
}

// rtPackets returns n real-time packets 4 ms apart on the controller clock,
// and their timestamps.
func rtPackets(n int) ([][]byte, []uint64) {
	pkts := make([][]byte, n)
	ts := make([]uint64, n)
	for i := range pkts {
		ts[i] = uint64(1000 + 4000*i)
		pkts[i] = buildRT(ts[i], 1, 1, 0)
	}
	return pkts, ts
}

func TestRTStream(t *testing.T) {
	t.Run("sends every sample in order", func(t *testing.T) {
		const n = 20
		pkts, want := rtPackets(n)
		srv := newFakeReportServer(t, pkts)
		s := newRTStream(context.Background(), srv.ln.Addr().String(), n, logging.NewTestLogger(t))
		t.Cleanup(s.close)

		test.That(t, receiveRT(t, s.samples(), n), test.ShouldResemble, want)
		test.That(t, s.Drops(), test.ShouldEqual, 0)
	})

	t.Run("drops and counts samples while the channel is full", func(t *testing.T) {
		const n = 20
		pkts, want := rtPackets(n)
		srv := newFakeReportServer(t, pkts)
		s := newRTStream(context.Background(), srv.ln.Addr().String(), 1, logging.NewTestLogger(t))
		t.Cleanup(s.close)

		// Nothing reads until every packet has been handled, so the channel holds the
		// first sample and the reader drops the rest without waiting.
		deadline := time.Now().Add(2 * time.Second)
		for s.Drops() < n-1 {
			if time.Now().After(deadline) {
				t.Fatalf("dropped %d samples, want %d", s.Drops(), n-1)
			}
			time.Sleep(5 * time.Millisecond)
		}
		test.That(t, receiveRT(t, s.samples(), 1), test.ShouldResemble, want[:1])
		test.That(t, s.Drops(), test.ShouldEqual, n-1)
	})

	t.Run("close closes the channel", func(t *testing.T) {
		pkts, _ := rtPackets(200)
		srv := newFakeReportServer(t, pkts)
		s := newRTStream(context.Background(), srv.ln.Addr().String(), 4, logging.NewTestLogger(t))

		receiveRT(t, s.samples(), 1)
		s.close()

		drained := make(chan struct{})
		go func() {
			for range s.samples() {
			}
			close(drained)
		}()
		select {
		case <-drained:
		case <-time.After(time.Second):
			t.Fatal("the channel was not closed")
		}
		s.close() // a second close is a no-op
	})

	t.Run("concurrent closes close the channel once", func(t *testing.T) {
		srv := newFakeReportServer(t)
		s := newRTStream(context.Background(), srv.ln.Addr().String(), 1, logging.NewTestLogger(t))
		var wg sync.WaitGroup
		for range 4 {
			wg.Add(1)
			go func() {
				defer wg.Done()
				s.close()
			}()
		}
		wg.Wait()
		_, ok := <-s.samples()
		test.That(t, ok, test.ShouldBeFalse)
	})

	t.Run("an unreachable port is not an error", func(t *testing.T) {
		var lc net.ListenConfig
		ln, err := lc.Listen(context.Background(), "tcp", "127.0.0.1:0")
		test.That(t, err, test.ShouldBeNil)
		addr := ln.Addr().String()
		test.That(t, ln.Close(), test.ShouldBeNil)

		s := newRTStream(context.Background(), addr, 1, logging.NewTestLogger(t))
		test.That(t, s, test.ShouldNotBeNil)
		s.close()
		_, ok := <-s.samples()
		test.That(t, ok, test.ShouldBeFalse)
	})

	t.Run("nil stream", func(t *testing.T) {
		var s *rtStream
		test.That(t, s.Drops(), test.ShouldEqual, 0)
		s.close()
	})
}

// TestRTRateOnHardware measures how often a real controller sends real-time
// report packets and checks they decode. It runs only when XARM_HOST names a
// reachable controller:
//
//	XARM_HOST=192.168.1.10 go test ./arm -run TestRTRateOnHardware -v
func TestRTRateOnHardware(t *testing.T) {
	host := os.Getenv("XARM_HOST")
	if host == "" {
		t.Skip("set XARM_HOST to a controller's address to measure its real-time report rate")
	}
	const packets = 1000

	var d net.Dialer
	ctx, cancel := context.WithTimeout(context.Background(), 30*time.Second)
	defer cancel()
	conn, err := d.DialContext(ctx, "tcp", rtReportAddr(host))
	test.That(t, err, test.ShouldBeNil)
	defer func() { _ = conn.Close() }()
	test.That(t, conn.SetReadDeadline(time.Now().Add(30*time.Second)), test.ShouldBeNil)

	buf := make([]byte, rtMaxLength)
	var s rtSample
	pkt, err := readPacket(conn, buf, rtMinLength, rtMaxLength)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, decodeRT(pkt, &s), test.ShouldBeNil)
	firstTS, size := s.ControllerUS, len(pkt)

	deltas := make([]uint64, 0, packets)
	prev := s.ControllerUS
	for range packets {
		pkt, err = readPacket(conn, buf, rtMinLength, rtMaxLength)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, decodeRT(pkt, &s), test.ShouldBeNil)
		deltas = append(deltas, s.ControllerUS-prev)
		prev = s.ControllerUS
	}

	slices.Sort(deltas)
	span := float64(s.ControllerUS-firstTS) / 1e6
	t.Logf("%d packets of %d bytes over %.2fs of controller time (%.1f Hz); timestamp delta us: min %d, median %d, p99 %d, max %d",
		packets, size, span, float64(packets)/span,
		deltas[0], deltas[len(deltas)/2], deltas[len(deltas)*99/100], deltas[len(deltas)-1])
	t.Logf("last sample: state=%d mode=%d cmdnum=%d actual_pos=%v", s.State, s.Mode, s.CmdNum, s.ActualPos)
}
