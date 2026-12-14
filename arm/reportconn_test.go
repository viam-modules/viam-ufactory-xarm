package arm

import (
	"bytes"
	"context"
	"errors"
	"net"
	"slices"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

// recordingConn is a reportConn whose onPacket copies each packet's state/mode
// byte, failing on the packets listed in failOn.
type recordingConn struct {
	*reportConn

	mu     sync.Mutex
	seen   []byte
	failOn map[byte]bool
}

func newRecordingConn(t *testing.T, addr string) *recordingConn {
	t.Helper()
	rc := &recordingConn{failOn: map[byte]bool{}}
	rc.reportConn = &reportConn{
		name:         "test report",
		addr:         addr,
		logger:       logging.NewTestLogger(t),
		minLen:       richMinLength,
		maxLen:       richMaxLength,
		staleAfter:   time.Second,
		retryInitial: 10 * time.Millisecond,
		retryCeiling: 50 * time.Millisecond,
		onPacket: func(pkt []byte) error {
			b := pkt[richOffsetStateMode]
			rc.mu.Lock()
			defer rc.mu.Unlock()
			rc.seen = append(rc.seen, b)
			if rc.failOn[b] {
				return errors.New("bad packet")
			}
			return nil
		},
	}
	t.Cleanup(rc.close)
	return rc
}

func (rc *recordingConn) waitForSeen(t *testing.T, n int) []byte {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for {
		rc.mu.Lock()
		seen := slices.Clone(rc.seen)
		rc.mu.Unlock()
		if len(seen) >= n {
			return seen
		}
		if time.Now().After(deadline) {
			t.Fatalf("saw %d packets, want %d: %v", len(seen), n, seen)
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func TestReportConn(t *testing.T) {
	t.Run("an onPacket error drops the connection and redials", func(t *testing.T) {
		srv := newFakeReportServer(t,
			[][]byte{buildRich(587, 1, 0, g1Load), buildRich(587, 2, 0, g1Load)},
			[][]byte{buildRich(587, 3, 0, g1Load)},
		)
		rc := newRecordingConn(t, srv.ln.Addr().String())
		rc.failOn[1] = true
		test.That(t, rc.start(context.Background(), true), test.ShouldBeNil)

		// The packet after the failing one, on the same connection, is never
		// handed over; the next one comes from the second connection.
		test.That(t, rc.waitForSeen(t, 2), test.ShouldResemble, []byte{1, 3})
	})

	t.Run("keeps retrying when the first dial fails and connecting is optional", func(t *testing.T) {
		var lc net.ListenConfig
		ln, err := lc.Listen(context.Background(), "tcp", "127.0.0.1:0")
		test.That(t, err, test.ShouldBeNil)
		addr := ln.Addr().String()
		test.That(t, ln.Close(), test.ShouldBeNil)

		rc := newRecordingConn(t, addr)
		test.That(t, rc.start(context.Background(), false), test.ShouldBeNil)

		ln, err = lc.Listen(context.Background(), "tcp", addr)
		if err != nil {
			t.Skipf("cannot listen on %s again: %v", addr, err)
		}
		go func() {
			c, err := ln.Accept()
			if err != nil {
				return
			}
			_, _ = c.Write(buildRich(587, 2, 0, g1Load))
			_ = c.Close()
		}()
		t.Cleanup(func() { _ = ln.Close() })
		test.That(t, rc.waitForSeen(t, 1), test.ShouldResemble, []byte{2})
	})

	t.Run("fails when the first dial fails and connecting is required", func(t *testing.T) {
		var lc net.ListenConfig
		ln, err := lc.Listen(context.Background(), "tcp", "127.0.0.1:0")
		test.That(t, err, test.ShouldBeNil)
		addr := ln.Addr().String()
		test.That(t, ln.Close(), test.ShouldBeNil)

		rc := newRecordingConn(t, addr)
		test.That(t, rc.start(context.Background(), true), test.ShouldNotBeNil)
		rc.close() // never started, so a no-op
	})
}

func TestReadPacketAllocs(t *testing.T) {
	data := buildRich(587, 0, 0, g1Load)
	buf := make([]byte, richMaxLength)
	r := bytes.NewReader(data)
	allocs := testing.AllocsPerRun(100, func() {
		r.Reset(data)
		if _, err := readPacket(r, buf, richMinLength, richMaxLength); err != nil {
			t.Fatal(err)
		}
	})
	test.That(t, allocs, test.ShouldEqual, 0)
}
