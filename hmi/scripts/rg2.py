"""OnRobot RG2 through the Compute Box Modbus TCP server (the same box the OnRobot web client uses).

Read: width and grip detection, polled in the background. Write: one width/force move, only through
Equipment.dispatch (robot stopped). Registers from the OnRobot RG2/RG6 Modbus map, unit 65.
Verified read-only on 2026-12-16: width with offset 29.1 mm, grip detected, matching the web client.
"""
import socket
import struct
from threading import Event, Lock, Thread
from time import monotonic

# RG2_HOST only for offline tests (e.g. 127.0.0.1 with nothing listening); default is the real Compute Box.
HOST, PORT, UNIT = __import__('os').environ.get('RG2_HOST', '192.168.1.1'), 502, 65
TARGET_FORCE, TARGET_WIDTH, CONTROL = 0, 1, 2  # 1/10 N, 1/10 mm, command
GRIP_WITH_OFFSET = 16  # move to the width measured between the fingertips (fingertip offset applied)
STOP_MOTION = 8  # halt the fingers where they are
FINGERTIP_OFFSET, ACTUAL_WIDTH, STATUS, WIDTH_WITH_OFFSET = 258, 267, 268, 275
BUSY, GRIP_DETECTED, SAFETY_ERROR = 1, 2, 64
FORCE_RANGE = (3., 40.)  # N, the web client's range
WIDTH_MAX = 110.  # mm without fingertips; the usable maximum is this minus twice the offset
POLL = .2
STALE = 1.


class Modbus:
    def __init__(self, host=HOST, port=PORT, unit=UNIT, timeout=1.):
        self.host, self.port, self.unit, self.timeout = host, port, unit, timeout
        self.lock = Lock()
        self.sock = None
        self.tid = 0

    def _exchange(self, pdu):
        with self.lock:
            for attempt in range(2):  # one reconnect: the box closes idle sockets
                try:
                    if self.sock is None:
                        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
                    self.tid = (self.tid + 1) & 0xFFFF
                    self.sock.sendall(struct.pack('>HHHB', self.tid, 0, len(pdu) + 1, self.unit) + pdu)
                    head = self._recv(7)
                    tid, _, length, _ = struct.unpack('>HHHB', head)
                    body = self._recv(length - 1)
                    if tid != self.tid:
                        raise OSError('modbus transaction mismatch')
                    if body[0] & 0x80:
                        raise OSError(f'modbus exception {body[1]}')
                    return body
                except OSError:
                    self.close()
                    if attempt:
                        raise

    def _recv(self, size):
        data = b''
        while len(data) < size:
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise OSError('modbus connection closed')
            data += chunk
        return data

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def read(self, address, count):
        body = self._exchange(struct.pack('>BHH', 3, address, count))
        return struct.unpack(f'>{count}H', body[2:2 + 2 * count])

    def write(self, address, values):
        values = list(values)
        self._exchange(struct.pack(f'>BHHB{len(values)}H', 16, address, len(values), 2 * len(values), *values))


class RG2:
    def __init__(self, bus=None):
        self.bus = bus or Modbus()
        self.state = None  # (time, dict)
        self.stopped = Event()

    def start(self):
        Thread(target=self.poll, daemon=True).start()
        return self

    def poll(self):
        while not self.stopped.wait(POLL):
            try:
                self.refresh()
            except OSError:
                pass  # snapshot() reports it stale

    def refresh(self):
        started = monotonic()
        offset, = self.bus.read(FINGERTIP_OFFSET, 1)
        _, status = self.bus.read(ACTUAL_WIDTH, 2)
        width, = self.bus.read(WIDTH_WITH_OFFSET, 1)
        self.state = (monotonic(), dict(
            width=round(width / 10, 1), offset=offset / 10, busy=bool(status & BUSY),
            grip=bool(status & GRIP_DETECTED), safety=bool(status & SAFETY_ERROR),
            maxWidth=round(WIDTH_MAX - 2 * offset / 10, 1), rtt=round((monotonic() - started) * 1000, 1)))

    def snapshot(self):
        state = self.state
        if not state or monotonic() - state[0] > STALE:
            return None
        return dict(state[1], age=round(monotonic() - state[0], 2))

    def valid(self, width, force):
        live = self.snapshot()
        return bool(live and not live['safety'] and 0 <= width <= live['maxWidth']
                    and FORCE_RANGE[0] <= force <= FORCE_RANGE[1])

    def grip(self, width, force):
        """One move to width (mm, between fingertips) with force (N). True when the box accepted it."""
        if not self.valid(width, force):
            return False
        self.bus.write(TARGET_FORCE, [round(force * 10), round(width * 10), GRIP_WITH_OFFSET])
        return True

    def stop(self):
        """E-STOP: halt the fingers. Sent even when the last reading is stale; raises if the box does not answer."""
        self.bus.write(CONTROL, [STOP_MOTION])
