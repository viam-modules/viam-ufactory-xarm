package arm

import (
	"context"
	"encoding/binary"
	"io"
	"net"
	"sync/atomic"
	"testing"

	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

// serveHeldReplies accepts one connection, reports each request on requested, and holds its
// reply until release delivers a value.
func serveHeldReplies(t *testing.T, requested chan<- struct{}, release <-chan struct{}) string {
	t.Helper()
	var lc net.ListenConfig
	ln, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	t.Cleanup(func() { _ = ln.Close() })
	go func() {
		conn, err := ln.Accept()
		if err != nil {
			return
		}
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
			requested <- struct{}{}
			<-release
			resp := append([]byte{}, header[:4]...)
			resp = binary.BigEndian.AppendUint16(resp, 2)
			resp = append(resp, header[6], 0)
			if _, err := conn.Write(resp); err != nil {
				return
			}
		}
	}()
	return ln.Addr().String()
}

func TestModbusConnFinishesExchangeAfterCancel(t *testing.T) {
	requested := make(chan struct{})
	release := make(chan struct{})
	addr := serveHeldReplies(t, requested, release)

	var resets atomic.Int32
	m := newModbusConn(addr, logging.NewTestLogger(t), func() { resets.Add(1) })
	test.That(t, m.connect(t.Context()), test.ShouldBeNil)
	t.Cleanup(func() { _ = m.close() })
	resets.Store(0)

	ctx, cancel := context.WithCancel(t.Context())
	errCh := make(chan error, 1)
	go func() {
		_, err := m.writeBytes(ctx, m.newCmd(regMap["GetError"]))
		errCh <- err
	}()
	<-requested
	cancel()
	release <- struct{}{}
	test.That(t, <-errCh, test.ShouldBeNil)
	test.That(t, resets.Load(), test.ShouldEqual, 0)

	// the socket is still in step: the next exchange on it succeeds
	go func() {
		_, err := m.writeBytes(t.Context(), m.newCmd(regMap["GetError"]))
		errCh <- err
	}()
	<-requested
	release <- struct{}{}
	test.That(t, <-errCh, test.ShouldBeNil)
	test.That(t, resets.Load(), test.ShouldEqual, 0)
}

func TestModbusConnSkipsExchangeWhenAlreadyCancelled(t *testing.T) {
	requested := make(chan struct{}, 1)
	addr := serveHeldReplies(t, requested, make(chan struct{}))

	var resets atomic.Int32
	m := newModbusConn(addr, logging.NewTestLogger(t), func() { resets.Add(1) })
	test.That(t, m.connect(t.Context()), test.ShouldBeNil)
	t.Cleanup(func() { _ = m.close() })
	resets.Store(0)

	ctx, cancel := context.WithCancel(t.Context())
	cancel()
	_, err := m.writeBytes(ctx, m.newCmd(regMap["GetError"]))
	test.That(t, err, test.ShouldBeError, context.Canceled)
	test.That(t, resets.Load(), test.ShouldEqual, 0)
	test.That(t, len(requested), test.ShouldEqual, 0)
}
