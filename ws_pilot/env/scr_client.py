"""Minimal SCR (Simulated Car Racing) UDP client. stdlib only, Python 3.9+."""
import re
import socket

_ITEM = re.compile(r"\(([^\s()]+)\s+([^()]*)\)")
# 19 track range finders, dense around 0 deg (same layout as the SCR default we use)
TRACK_ANGLES = (-45, -19, -12, -7, -4, -2.5, -1.7, -1, -.5, 0, .5, 1, 1.7, 2.5, 4, 7, 12, 19, 45)


def parse_sensors(msg):
    """'(speedX 1.2)(track 1 2 3)' -> {'speedX': 1.2, 'track': [1.0, 2.0, 3.0]}."""
    out = {}
    for key, val in _ITEM.findall(msg):
        nums = [float(x) for x in val.split()]
        out[key] = nums[0] if len(nums) == 1 else nums
    return out


class SCRClient:
    def __init__(self, port=3001, host="localhost", sid="SCR", timeout=1.0, angles=TRACK_ANGLES):
        self.addr = (host, port)
        self.sid = sid
        self.angles = angles
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.timeout = timeout
        self.drained = 0
        self.sock.settimeout(timeout)

    def connect(self, tries=300):
        """Handshake; returns True once the server identified us (waits for the race to start)."""
        init = "%s(init %s)" % (self.sid, " ".join(str(a) for a in self.angles))
        for _ in range(tries):
            self.sock.sendto(init.encode(), self.addr)
            try:
                data, _a = self.sock.recvfrom(1000)
            except socket.timeout:
                continue
            except ConnectionResetError:   # Windows: ICMP port unreachable while TORCS is still starting
                import time
                time.sleep(0.5)
                continue
            if b"***identified***" in data:
                return True
        return False

    def recv(self):
        """Return sensor dict, {'_shutdown': True} / {'_restart': True}, or None on timeout."""
        try:
            data, _a = self.sock.recvfrom(10000)
        except socket.timeout:
            return None
        # drain stale datagrams: always act on the newest sensor message (keeps request/reply in step)
        self.sock.setblocking(False)
        try:
            while True:
                data, _a = self.sock.recvfrom(10000)
                self.drained += 1
        except (BlockingIOError, OSError):
            pass
        finally:
            self.sock.settimeout(self.timeout)
        text = data.decode(errors="ignore").strip("\x00")
        if "***shutdown***" in text:
            return {"_shutdown": True}
        if "***restart***" in text:
            return {"_restart": True}
        if "***identified***" in text:
            return self.recv()
        return parse_sensors(text)

    def send(self, accel=0.0, brake=0.0, gear=1, steer=0.0, clutch=0.0, meta=0):
        msg = "(accel %.4f)(brake %.4f)(gear %d)(steer %.4f)(clutch %.4f)(focus 0)(meta %d)" % (
            accel, brake, gear, steer, clutch, meta)
        self.sock.sendto(msg.encode(), self.addr)

    def close(self):
        self.sock.close()
