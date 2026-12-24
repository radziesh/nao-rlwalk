"""Virtual joystick for NAO walking (PC, Python 3, no extra packages).

  python client/joystick.py 192.168.1.20      # robot address; 127.0.0.1 = simulation

Left mouse button:  up/down = forward/backward, left/right = turn
Right mouse button: up/down = forward/backward, left/right = side step
STAND UP = the robot gets up through ALMotion (also from the floor), the policy does not start; ignored while the policy is running.
Releasing the button = stand. STOP (also space and Esc) = policy off, the robot sits down.
"""
import math
import socket
import sys
import time
import tkinter as tk

PORT = 17005
VF, VB, VS, WZ = 0.30, 0.12, 0.07, 0.6        # full deflection: forward, backward, sideways [m/s], turn [rad/s]
DEAD, R, K, C0 = 0.12, 130, 34, 170           # dead zone, pad radius, knob radius, centre
BG, PAD, FG, DIM, ACC, RED, OK = "#15181d", "#22272f", "#e8ebf0", "#8b94a3", "#4c9dff", "#e5484d", "#3dbf7a"


def shape(x, y, strafe, gain):
    """Knob deflection (-1..1, y up) -> (vx, vy, wz); dead zone and a gentle centre."""
    r = math.hypot(x, y)
    if r < DEAD:
        return 0.0, 0.0, 0.0
    k = min(1.0, (r - DEAD) / (1 - DEAD)) / r * gain
    x, y = x * k, y * k
    x = 0.0 if abs(x) < 0.08 * gain else x     # easier to walk perfectly straight
    vx = y * (VF if y > 0 else VB)
    return (vx, -x * VS, 0.0) if strafe else (vx, 0.0, -x * WZ)


class App:
    def __init__(self, root, host):
        self.root, self.cmd, self.strafe, self.stop, self.rx, self.st = root, (0.0, 0.0, 0.0), False, False, 0.0, None
        self.up = 0.0                                             # until when the stand-up request is sent
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.addr, self.addr_txt = None, None
        root.title("NAO - joystick"); root.configure(bg=BG); root.resizable(False, False)
        top = tk.Frame(root, bg=BG); top.pack(fill="x", padx=16, pady=(14, 4))
        tk.Label(top, text="Robot address", bg=BG, fg=DIM, font=("Segoe UI", 10)).pack(side="left")
        self.host = tk.StringVar(value=host)
        tk.Entry(top, textvariable=self.host, width=17, bg=PAD, fg=FG, insertbackground=FG, relief="flat",
                 font=("Segoe UI", 11)).pack(side="left", padx=8, ipady=3)
        self.led = tk.Label(top, text="no connection", bg=BG, fg=RED, font=("Segoe UI", 10, "bold")); self.led.pack(side="right")
        c = self.c = tk.Canvas(root, width=2 * C0, height=2 * C0, bg=BG, highlightthickness=0, cursor="hand2"); c.pack(padx=16)
        c.create_oval(C0 - R, C0 - R, C0 + R, C0 + R, fill=PAD, outline="#39414d", width=2)
        d = DEAD * R; c.create_oval(C0 - d, C0 - d, C0 + d, C0 + d, outline="#39414d")
        c.create_line(C0, C0 - R, C0, C0 + R, fill="#2d343e"); c.create_line(C0 - R, C0, C0 + R, C0, fill="#2d343e")
        for x, y, t in ((C0, 18, "forward"), (C0, 2 * C0 - 18, "back")):
            c.create_text(x, y, text=t, fill=DIM, font=("Segoe UI", 10))
        self.side = c.create_text(C0, C0 + R - 18, text="left / right: turn", fill=DIM, font=("Segoe UI", 9))
        self.knob = c.create_oval(0, 0, 0, 0, fill=ACC, outline=""); self.place(0, 0)
        for b, s in ((1, False), (3, True)):
            c.bind(f"<ButtonPress-{b}>", lambda e, s=s: self.drag(e, s)); c.bind(f"<B{b}-Motion>", lambda e, s=s: self.drag(e, s))
            c.bind(f"<ButtonRelease-{b}>", lambda e: self.release())
        tk.Label(root, text="Left button: turn    Right button: side step", bg=BG, fg=DIM, font=("Segoe UI", 9)).pack()
        self.gain = tk.IntVar(value=60)
        tk.Scale(root, from_=20, to=100, orient="horizontal", variable=self.gain, label="Maximum speed [%]", bg=BG, fg=FG,
                 troughcolor=PAD, highlightthickness=0, activebackground=ACC, font=("Segoe UI", 9)).pack(fill="x", padx=16, pady=(6, 0))
        self.vel = tk.Label(root, bg=BG, fg=FG, font=("Consolas", 12)); self.vel.pack(pady=(8, 0))
        self.tel = tk.Label(root, bg=BG, fg=DIM, font=("Segoe UI", 10)); self.tel.pack()
        self.btn = tk.Button(root, text="STOP  (space)", command=self.do_stop, bg=RED, fg="white", activebackground="#b9363a",
                             activeforeground="white", relief="flat", font=("Segoe UI", 14, "bold"), takefocus=0)
        self.btn.pack(fill="x", padx=16, pady=(14, 6), ipady=6)
        tk.Button(root, text="STAND UP", command=self.stand_up, bg="#39414d", fg=FG, activebackground="#4a5463", activeforeground=FG,
                  relief="flat", font=("Segoe UI", 11, "bold"), takefocus=0).pack(fill="x", padx=16, pady=(0, 14), ipady=3)
        root.bind_all("<space>", lambda e: self.do_stop()); root.bind_all("<Escape>", lambda e: self.do_stop())
        root.bind("<FocusOut>", lambda e: root.after(100, lambda: self.release() if root.focus_displayof() is None else None))
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.tick()

    def place(self, x, y):
        self.c.coords(self.knob, C0 + x * R - K, C0 - y * R - K, C0 + x * R + K, C0 - y * R + K)

    def drag(self, e, strafe):
        if self.stop:
            return
        x, y = (e.x - C0) / R, (C0 - e.y) / R
        r = max(1.0, math.hypot(x, y)); x, y = x / r, y / r
        self.c.itemconfig(self.side, text="left / right: " + ("side step" if strafe else "turn"))
        self.place(x, y); self.cmd = shape(x, y, strafe, self.gain.get() / 100)

    def release(self):
        self.cmd = (0.0, 0.0, 0.0); self.place(0, 0)

    def stand_up(self):
        self.release(); self.up = time.time() + 0.4               # a few packets, in case one gets lost

    def do_stop(self):
        self.stop = True; self.release()
        self.btn.config(text="STOPPED - click to unlock", bg="#5a6270", command=self.rearm)

    def rearm(self):
        self.stop = False; self.btn.config(text="STOP  (space)", bg=RED, command=self.do_stop)

    def send(self):
        h = self.host.get().strip()
        if h != self.addr_txt:                                   # the name is resolved once, after the field changes
            self.addr_txt, self.addr = h, None
            try:
                socket.inet_aton(h); self.addr = (h, PORT)
            except OSError:
                if h.endswith(".local"):
                    try: self.addr = (socket.gethostbyname(h), PORT)
                    except OSError: pass
        if self.addr:
            try:
                self.sock.sendto(("NRL1 %d %.4f %.4f %.4f %d" % ((int(time.time() * 1000),) + tuple(self.cmd) + (1 if self.stop else 2 if time.time() < self.up else 0,))).encode(), self.addr)
            except OSError:
                pass

    def tick(self):
        self.send()
        for _ in range(20):
            try:
                p = self.sock.recvfrom(256)[0].decode("ascii", "ignore").split()
            except OSError:
                break
            if len(p) == 9 and p[0] == "NRL1":
                self.rx, self.st = time.time(), p[1:]
        live = time.time() - self.rx < 1.0
        s = self.st[0] if live else None
        self.led.config(text={"walking": "walking", "standing": "standing", "finished": "policy off", "fallen": "FALLEN"}.get(s, "no connection"),
                        fg=OK if s in ("walking", "standing") else RED)
        self.vel.config(text="forward %+.2f m/s   side %+.2f m/s   turn %+.2f" % tuple(v + 0.0 for v in self.cmd))
        self.tel.config(text="tilt %s°   battery %.0f%%   motor %s °C   late %s%%" %
                        (self.st[4], float(self.st[5]) * 100, self.st[6], self.st[7]) if live else "run on the robot: qicli call RLWalk.start")
        self.root.after(50, self.tick)

    def close(self):
        self.cmd = (0.0, 0.0, 0.0)
        self.send(); self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root, sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1")
    root.mainloop()
