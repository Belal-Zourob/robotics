"""Transport for isfr_bridge's two ZeroMQ sockets: no robot semantics here.

Commands go out on a REQ socket, one at a time, each acknowledged by the
bridge — see isfr_bridge.cpp for the request/reply protocol. Sensor readings
arrive on a PUB socket as single frames, `topic NUL header [NUL data]`; a
client opens one SUB socket per topic it actually reads.

Every SUB socket sets ZMQ_CONFLATE, so it holds only the newest message on
its topic and a read always returns that. This is not merely a convenience.
A queueing subscriber that is not read pushes back through the kernel's TCP
buffers to the bridge's PUB socket, and a full PUB queue drops the *new*
message, not the oldest: a topic left unread for ~80 steps then held only
stale samples, and in sync mode the current tick's sample was never
delivered at all. A conflating subscriber never pushes back, so nothing
upstream of it ever drops. CONFLATE mangles multipart messages (it keeps only
the last frame), which is why the bridge publishes one frame per message.
See DECISIONS.md for both.
"""

from __future__ import annotations

import json
import time

import zmq


class Bus:
    def __init__(
        self, pub_port: int = 5555, cmd_port: int = 5556, timeout_ms: int = 1000
    ) -> None:
        # timeout_ms is deliberately shorter than isfr_bridge.cpp's
        # SYNC_TIMEOUT_MS (2000): if they were equal, a client sitting
        # exactly at its limit would time out at the same instant the bridge
        # drops it back to free-running, and the two sides would disagree
        # about mode with no error on either.
        #
        # No host parameter: isfr_bridge only ever binds 127.0.0.1 (there is
        # no authentication on this bus), so a parameter suggesting
        # otherwise would invite a bad idea rather than a real option.
        self._ctx = zmq.Context.instance()
        self._pub_addr = f"tcp://127.0.0.1:{pub_port}"
        self._subscribers: dict[str, zmq.Socket] = {}
        # Last (header, data) seen on each topic. A read takes the socket's
        # one message, so a caller that needs the same sample twice in one
        # tick (normal in sync mode) has nothing to re-read; Robot decides
        # when serving this cache is correct — transport keeps it, semantics
        # use it.
        self._cache: dict[str, tuple[dict, bytes | None]] = {}

        self._cmd = self._ctx.socket(zmq.REQ)
        self._cmd.setsockopt(zmq.LINGER, 0)
        self._cmd.setsockopt(zmq.RCVTIMEO, timeout_ms)
        # A timed-out request leaves a REQ socket unable to send again until
        # its reply arrives — these two options relax that strict
        # alternation so a dropped reply does not wedge the socket.
        self._cmd.setsockopt(zmq.REQ_RELAXED, 1)
        self._cmd.setsockopt(zmq.REQ_CORRELATE, 1)
        self._cmd.connect(f"tcp://127.0.0.1:{cmd_port}")

    def call(self, op: str, **fields) -> dict:
        """Send one command and return the bridge's JSON reply. Raises
        zmq.error.Again if the bridge does not answer within timeout_ms, and
        ValueError if a field is not finite — nlohmann rejects the bare NaN
        Python's json would emit, so this fails locally where the offending
        field can still be named rather than as an opaque bridge error."""
        payload = json.dumps({"op": op, **fields}, allow_nan=False)
        self._cmd.send(payload.encode())
        return self._cmd.recv_json()

    def latest(
        self, topic: str, timeout_ms: int | None
    ) -> tuple[dict, bytes | None] | None:
        """The most recent (header, data) published on topic, where data is
        the raw bytes for image topics and None otherwise. Waits up to
        timeout_ms for a message this socket has not yet returned (0 to not
        wait at all, None to block indefinitely); returns None on
        timeout."""
        sock = self._subscriber(topic)
        if timeout_ms is None:
            frame = sock.recv()
        else:
            if not sock.poll(timeout_ms, zmq.POLLIN):
                return None
            frame = sock.recv(flags=zmq.NOBLOCK)
        parts = frame.split(b"\0", 2)
        if len(parts) < 2 or not parts[1]:
            raise ValueError(f"'{topic}' message had no JSON header")
        header = json.loads(parts[1])
        data = parts[2] if len(parts) > 2 else None
        self._cache[topic] = (header, data)
        return header, data

    def latest_after(
        self, topic: str, after_tick: int, timeout_ms: int | None
    ) -> tuple[dict, bytes | None] | None:
        """latest(), but keep reading until a message whose header `tick` is
        strictly greater than after_tick — so a caller polling for its next
        sample never gets handed the one it already has. Returns None if
        nothing newer arrives within timeout_ms.

        The socket conflates, so several newer messages published meanwhile
        means the newest wins. A header with no `tick` counts as tick 0 (only
        the publisher's own bookkeeping puts one there, but be defensive)."""
        deadline = (
            None if timeout_ms is None else time.monotonic() + timeout_ms / 1000.0
        )
        while True:
            remaining = (
                None
                if deadline is None
                else max(0, int((deadline - time.monotonic()) * 1000))
            )
            result = self.latest(topic, remaining)
            if result is not None and result[0].get("tick", 0) > after_tick:
                return result
            if deadline is not None and time.monotonic() >= deadline:
                return None

    def cached(self, topic: str) -> tuple[dict, bytes | None] | None:
        """The last (header, data) latest() returned for topic, or None if it
        has never been read. No I/O — the caller decides whether a cached
        sample is still acceptable."""
        return self._cache.get(topic)

    def ensure_subscribed(self, topic: str) -> None:
        """Create the SUB socket for topic now if it does not exist, so its
        subscription can propagate to the publisher before the first read.
        No I/O beyond the connect."""
        self._subscriber(topic)

    def _subscriber(self, topic: str) -> zmq.Socket:
        sock = self._subscribers.get(topic)
        if sock is None:
            sock = self._ctx.socket(zmq.SUB)
            # Set before connect: it selects the pipe type the connection
            # gets. See the module docstring for why this is required.
            sock.setsockopt(zmq.CONFLATE, 1)
            # The trailing NUL is the frame's separator, so "sensor/scan"
            # cannot also match a topic it happens to prefix.
            sock.setsockopt(zmq.SUBSCRIBE, topic.encode() + b"\0")
            sock.connect(self._pub_addr)
            self._subscribers[topic] = sock
        return sock

    def close(self) -> None:
        for sock in self._subscribers.values():
            sock.close(0)
        self._subscribers.clear()
        self._cmd.close(0)
