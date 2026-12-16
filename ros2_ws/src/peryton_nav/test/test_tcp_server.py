import json
import logging
import socket
import time

from peryton_nav.core.tcp_server import TcpServer


def _recv_lines(sock, n, timeout=3.0):
    sock.settimeout(timeout)
    buf = b""
    end = time.time() + timeout
    while buf.count(b"\n") < n and time.time() < end:
        buf += sock.recv(65536)
    return [json.loads(x) for x in buf.split(b"\n") if x.strip()]


def test_roundtrip_two_clients():
    srv = TcpServer("127.0.0.1", 0, logging.getLogger("t"))
    port = srv.srv.getsockname()[1]
    srv.start()
    try:
        a = socket.create_connection(("127.0.0.1", port))
        b = socket.create_connection(("127.0.0.1", port))
        for _ in range(100):
            if srv.count == 2:
                break
            time.sleep(0.02)
        assert srv.count == 2
        srv.broadcast({"t": "state", "v": 1})
        assert _recv_lines(a, 1)[0] == {"t": "state", "v": 1}
        assert _recv_lines(b, 1)[0] == {"t": "state", "v": 1}

        a.sendall(b'{"cmd":"pause"}\n{"cmd":"resu')
        a.sendall(b'me"}\n')
        got = [srv.inbox.get(timeout=2)[1] for _ in range(2)]
        assert got == [b'{"cmd":"pause"}', b'{"cmd":"resume"}']

        a.close()
        for _ in range(100):
            if srv.count == 1:
                break
            time.sleep(0.02)
        assert srv.count == 1
    finally:
        srv.running = False


def test_large_map_message_arrives_intact():
    srv = TcpServer("127.0.0.1", 0, logging.getLogger("t"))
    port = srv.srv.getsockname()[1]
    srv.start()
    try:
        c = socket.create_connection(("127.0.0.1", port))
        for _ in range(100):
            if srv.count:
                break
            time.sleep(0.02)
        big = "x" * 2_000_000
        srv.broadcast({"t": "map", "png": big})
        msg = _recv_lines(c, 1, timeout=10)[0]
        assert len(msg["png"]) == len(big)
    finally:
        srv.running = False
