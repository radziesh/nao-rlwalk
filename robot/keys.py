# -*- coding: utf-8 -*-
"""Keyboard control in a terminal ON THE ROBOT (ssh nao@<robot>, Python 2.7), the same keys as in Webots.

  python keys.py

  T            stand up slowly and start the policy (RLWalk.start)
  hold W S     forward / backward          hold A D   sideways          hold Q E   turn
  W then E     (keep W, press E) = curve; release everything before turning in place
  1-5          speed 20-100 %
  U            only stand up through ALMotion, without the policy (RLWalk.standUp)
  X or space   STOP: the robot puts its feet together, sits down and turns the motors off
  Ctrl+C       the same STOP, then the program ends

A terminal sends no "key released" event, only repetitions of a held key, so the robot stops about 0.25 s
after a key is released (0.7 s if it was only tapped). If the connection drops, no more packets arrive and
the robot stops walking within 0.5 s and keeps its balance (it does not sit down: use X).
Head touch or a fall = all motors limp, as always. Velocity goes over UDP 17005, like client/joystick.py.
"""
from __future__ import print_function
import math
import select
import socket
import subprocess
import sys
import termios
import threading
import time
import tty

PORT = 17005
LO, HI = (-0.12, -0.07, -0.6), (0.30, 0.07, 0.6)
KEYMAP = {"W": (HI[0], 0, 0), "S": (LO[0], 0, 0), "A": (0, HI[1], 0), "D": (0, LO[1], 0), "Q": (0, 0, HI[2]), "E": (0, 0, LO[2])}
TAP, REPEAT = 0.70, 0.25          # how long a key counts as held: before its first repetition / after a repetition
CURVE = (set("WS"), set("QE"))
KEY_MIN = (0.04, 0.04, 0.16)      # the robot walks only if |vx|+|vy|+0.25|wz| >= 0.03: a held key gives at least this (A/D at 20-40 % would stand still)    # only these pairs combine; any other new key replaces the held one


def one_line(s):
    return " ".join(str(s).split())


def call(method):
    """RLWalk.<method>() through NAOqi; qicli if the Python SDK is not available or its call fails.
    The whole error goes into one line (NAOqi errors span several lines and the last one is only the method name)."""
    errs = []
    try:
        from naoqi import ALProxy
        return one_line(ALProxy("RLWalk", "127.0.0.1", 9559).call(method))      # not proxy.<method>: NAOqi 2.1 raises "start"
    except ImportError:
        pass
    except Exception as e:
        errs.append("naoqi: " + one_line(e))
    try:
        p = subprocess.Popen(["qicli", "call", "RLWalk." + method], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        out = one_line(p.communicate()[0].decode("utf8", "replace"))
        if p.returncode == 0:
            return out
        errs.append("qicli: " + out)
    except Exception as e:
        errs.append("qicli: " + one_line(e))
    msg = "error: " + " | ".join(errs)
    try:
        with open("/home/nao/keys_errors.log", "a") as f:
            f.write(time.strftime("%H:%M:%S ") + method + " " + msg + "\n")
    except IOError:
        pass
    return msg


class Keys(object):
    """Held movement keys reconstructed from the terminal's key repetitions."""
    def __init__(self):
        self.last, self.rep = {}, {}

    def press(self, k, now):
        held = self.held(now)
        if held and k not in held:
            pair = any(k in a and held <= b or k in b and held <= a for a, b in (CURVE, CURVE[::-1]))
            if not pair:
                self.last, self.rep = {}, {}
        self.rep[k] = k in self.last and now - self.last[k] < TAP
        self.last[k] = now

    def held(self, now):
        alive = set(k for k, t in self.last.items() if now - t < (REPEAT if self.rep.get(k) else TAP))
        if not alive:
            self.last, self.rep = {}, {}
            return set()
        return set(self.last)          # a key of a curve stays held while the other one is still repeating

    def velocity(self, now, speed):
        v = [speed * sum(KEYMAP[k][i] for k in self.held(now)) for i in range(3)]
        v = [0. if x == 0 else (x if abs(x) >= KEY_MIN[i] else math.copysign(KEY_MIN[i], x)) for i, x in enumerate(v)]
        return [min(HI[i], max(LO[i], v[i])) for i in range(3)]


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    addr = ("127.0.0.1", PORT)
    keys, speed, stop, seq = Keys(), 0.6, [0], [int(time.time() * 1000)]
    info = {"state": "?", "line": ""}

    def background(method):
        def run():
            info["line"] = "%s -> %s" % (method, call(method)[:160])
        threading.Thread(target=run).start()

    def send(v):
        seq[0] += 1
        try:
            sock.sendto(("NRL1 %d %.4f %.4f %.4f %d" % (seq[0], v[0], v[1], v[2], stop[0])).encode(), addr)
        except socket.error:
            pass

    def do_stop(why):
        stop[0] = 1
        info["line"] = why + ": stopping, the robot sits down"
        for _ in range(5):
            send([0.0, 0.0, 0.0]); time.sleep(0.02)

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(__doc__.split("\n\n")[1])
    try:
        tty.setcbreak(fd)
        nxt = 0.0
        while True:
            r = select.select([sys.stdin], [], [], 0.02)[0]
            now = time.time()
            if r:
                c = sys.stdin.read(1)
                if c == "\x1b":                                     # arrows and other escape sequences: ignore the whole sequence
                    while select.select([sys.stdin], [], [], 0.01)[0]: sys.stdin.read(1)
                    continue
                k = c.upper()
                if k in KEYMAP:
                    if not stop[0]: keys.press(k, now)
                elif k and k in "12345":
                    speed = int(k) / 5.0
                elif k == "T":
                    stop[0] = 0; keys = Keys(); background("start")
                elif k == "U":
                    background("standUp")
                elif k == "X" or c == " ":
                    do_stop(k == "X" and "X" or "space")
            if now >= nxt:
                nxt = now + 0.05
                v = keys.velocity(now, speed) if not stop[0] else [0.0, 0.0, 0.0]
                send(v)
                try:
                    while True:
                        p = sock.recvfrom(256)[0].decode("ascii", "replace").split()
                        if len(p) == 9 and p[0] == "NRL1":
                            info["state"] = "%s  tilt %s deg  battery %.0f%%  motor %s C" % (p[1], p[5], float(p[6]) * 100, p[7])
                except (socket.error, ValueError):
                    pass
                sys.stdout.write("\r\033[K%-8s %3d%%  vx %+.2f vy %+.2f wz %+.2f | %s | %s" %
                                 ("".join(sorted(keys.held(now))) or "-", int(speed * 100), v[0], v[1], v[2], info["state"], info["line"]))
                sys.stdout.flush()
    except KeyboardInterrupt:
        do_stop("Ctrl+C")
        print()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


if __name__ == "__main__":
    main()
