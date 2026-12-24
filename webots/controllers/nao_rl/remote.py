# -*- coding: utf-8 -*-
"""Velocity receiver for the joystick (UDP). Works in Python 2.7 (robot) and 3 (simulation).

PC -> robot:  "NRL1 <no> <vx> <vy> <wz> <0 / 1 stop / 2 stand up>"  about 20 times/s
robot -> PC:  "NRL1 <state> <vx> <vy> <wz> <tilt_deg> <battery> <temp> <late_%>"
No packet for 0.5 s = zero velocity (the robot stops and keeps its balance).
After the first packet it listens only to that one IP address.
"""
import socket
import time

PORT, TIMEOUT = 17005, 0.5
LIM = ((-0.12, 0.30), (-0.07, 0.07), (-0.6, 0.6))


class Remote(object):
    def __init__(self, port=PORT, host=""):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind((host, port))
        self.s.setblocking(False)
        self.peer, self.seq, self.last, self.cmd, self.stop = None, -1, None, [0.0] * 3, False

    def poll(self, now=None):
        """Returns [vx, vy, wz]; never blocks."""
        now = time.time() if now is None else now
        for _ in range(50):
            try:
                data, addr = self.s.recvfrom(256)
            except (socket.error, OSError):
                break
            try:
                p = data.decode("ascii").split()
                if len(p) != 6 or p[0] != "NRL1":
                    continue
                seq, v, stop = int(p[1]), [float(x) for x in p[2:5]], p[5] == "1"
            except (ValueError, UnicodeDecodeError):
                continue
            if not all(-10.0 < x < 10.0 for x in v):            # also rejects nan/inf
                continue
            if self.peer is None:
                print("joystick connected: %s" % addr[0])
            elif addr[0] != self.peer[0]:
                continue
            self.stop = self.stop or stop
            if seq > self.seq:
                self.peer, self.seq, self.last = addr, seq, now
                self.cmd = [min(hi, max(lo, x)) for x, (lo, hi) in zip(v, LIM)]
        if self.last is None or now - self.last > TIMEOUT:
            self.cmd = [0.0] * 3
        return list(self.cmd)

    def reply(self, state, cmd, tilt=0.0, batt=0.0, temp=0.0, late=0.0):
        if self.peer:
            try:
                self.s.sendto(("NRL1 %s %.3f %.3f %.3f %.1f %.2f %.0f %.1f" %
                               ((state,) + tuple(cmd) + (tilt, batt, temp, late))).encode("ascii"), self.peer)
            except (socket.error, OSError):
                pass
