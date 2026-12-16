"""Non-blocking multi-client TCP server for the GCS link (ROS-free, used by gcs_bridge)."""
import queue
import selectors
import socket
import threading

from peryton_nav.core import protocol as P


class _Client:
    def __init__(self, sock, addr):
        self.sock, self.addr = sock, addr
        self.rx = P.LineBuffer()
        self.tx = bytearray()


class TcpServer(threading.Thread):
    """Non-blocking multi-client server. Thread-safe broadcast(); received lines go to `inbox`."""

    MAX_TX = 8 * 1024 * 1024  # drop a client that can't keep up rather than buffering forever

    def __init__(self, host, port, logger):
        super().__init__(daemon=True)
        self.sel = selectors.DefaultSelector()
        self.lock = threading.Lock()
        self.clients: dict[socket.socket, _Client] = {}
        self.inbox: queue.Queue = queue.Queue()
        self.new_clients: queue.Queue = queue.Queue()
        self.log = logger
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(4)
        self.srv.setblocking(False)
        self.sel.register(self.srv, selectors.EVENT_READ)
        self.running = True

    def broadcast(self, msg: dict, only=None):
        data = P.encode(msg)
        with self.lock:
            for c in list(self.clients.values()):
                if only is not None and c is not only:
                    continue
                if len(c.tx) > self.MAX_TX:
                    self.log.warning(f"GCS {c.addr} too slow; disconnecting")
                    self._drop(c)
                    continue
                c.tx += data

    @property
    def count(self):
        with self.lock:
            return len(self.clients)

    def _drop(self, c):
        try:
            self.sel.unregister(c.sock)
        except (KeyError, ValueError):
            pass
        c.sock.close()
        self.clients.pop(c.sock, None)
        self.log.info(f"GCS disconnected: {c.addr}")

    def run(self):
        while self.running:
            for key, ev in self.sel.select(timeout=0.02):
                if key.fileobj is self.srv:
                    s, addr = self.srv.accept()
                    s.setblocking(False)
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    c = _Client(s, addr)
                    with self.lock:
                        self.clients[s] = c
                    self.sel.register(s, selectors.EVENT_READ)
                    self.log.info(f"GCS connected: {addr}")
                    self.new_clients.put(c)
                    continue
                with self.lock:
                    c = self.clients.get(key.fileobj)
                if c is None:
                    continue
                try:
                    data = c.sock.recv(65536)
                except (BlockingIOError, InterruptedError):
                    continue
                except OSError:
                    data = b""
                if not data:
                    with self.lock:
                        self._drop(c)
                    continue
                try:
                    for line in c.rx.feed(data):
                        self.inbox.put((c, line))
                except P.ProtocolError as e:
                    self.broadcast(P.ack("?", False, str(e)), only=c)
            with self.lock:
                for c in list(self.clients.values()):
                    if c.tx:
                        try:
                            n = c.sock.send(c.tx)
                            del c.tx[:n]
                        except (BlockingIOError, InterruptedError):
                            pass
                        except OSError:
                            self._drop(c)
