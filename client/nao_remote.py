"""NAO remote control (PC, Windows, Python 3): connects to the RLWalk module on the robot through NAOqi, port 9559.

  python client/nao_remote.py [robot address]          # 127.0.0.1 = Webots world *_naoqi

Velocity sources (the first active one in this order wins):
  1. keyboard  (window focused)  hold W/S = forward/back, A/D = sideways, Q/E = turn, two keys = curve;
               T = start, U = only stand up, X or space = STOP and sit down, 1-5 = speed 20-100 %
  2. on-screen buttons Q W E A S D (held with the mouse; W/S + Q/E combine into a curve, like on the phone page)
  3. on-screen pad + bar          square pad: up/down = W/S, left/right = Q/E (snaps to exactly straight / turn in place
                                  near the centre lines); bar below it = A/D side step; releasing = stand
  4. game pad (XInput, e.g. Xbox) left stick = forward/back and sideways, right stick = turn;
                                  A = start, B = STOP and sit down, Y = only stand up
  5. Pelco-D joystick (RS485 -> USB adapter): tilt = W/S, pan = Q/E, zoom = A/D (tele = A, wide = D);
                                  preset 1 = start, 2 = STOP and sit down, 3 = only stand up
The velocity is sent 20 times/s; the module stops walking 0.5 s after the last one, so a lost connection
or a closed program makes the robot stand still in balance. Head touch or a fall = motors limp, as always.
Needs client/bin/naoqi_link.exe (client/build_link.bat) and pyserial for Pelco-D.
"""
import ctypes, math, os, pathlib, queue, subprocess, sys, threading, time
import tkinter as tk
from tkinter import ttk

HERE = pathlib.Path(__file__).resolve().parent
SDK = HERE.parent / "webots/naoqi/sdk"
LO, HI = (-0.12, -0.07, -0.6), (0.30, 0.07, 0.6)
KEY_MIN = (0.04, 0.04, 0.16)
DEAD, SNAP = 0.12, 0.1                                   # dead zone as on the phone page; pad snaps to the centre lines within 10 %
CURVE = ("ws", "qe")                                     # on-screen buttons: only these pairs combine
KEYMAP = {"w": (HI[0], 0, 0), "s": (LO[0], 0, 0), "a": (0, HI[1], 0), "d": (0, LO[1], 0), "q": (0, 0, HI[2]), "e": (0, 0, LO[2])}
BG, PAD, FG, DIM, ACC, RED, OK = "#15181d", "#22272f", "#e8ebf0", "#8b94a3", "#4c9dff", "#e5484d", "#3dbf7a"
clip = lambda v: [min(HI[i], max(LO[i], v[i])) for i in range(3)]


def axes(fwd, side, turn):
    """Deflections -1..1 (forward, left, turn left) -> velocity."""
    return clip([fwd * (HI[0] if fwd > 0 else -LO[0]), side * HI[1], turn * HI[2]])


# ------------------------------------------------------------------ NAOqi link (port 9559)
class Link:
    """naoqi_link.exe in the background: one request at a time, answers 'R ...' / 'E ...'."""
    def __init__(self):
        self.p, self.q, self.host, self.ok, self.state, self.msg = None, queue.Queue(), None, False, "", ""
        self.vel, self.cmds, self.lock = [0.0, 0.0, 0.0], [], threading.Lock()
        threading.Thread(target=self.run, daemon=True).start()

    def connect(self, host):
        with self.lock: self.host = host.strip(); self.close()

    def close(self):
        if self.p:
            try: self.p.kill()
            except OSError: pass
        self.p, self.ok = None, False

    def call(self, method):
        with self.lock: self.cmds.append(method)

    def _start(self):
        exe = HERE / "bin/naoqi_link.exe"
        if not exe.exists(): self.msg = "missing client/bin/naoqi_link.exe (run client/build_link.bat)"; return False
        env = dict(os.environ, PATH=f"{SDK / 'bin'};{SDK / 'lib'};" + os.environ["PATH"])
        self.p = subprocess.Popen([str(exe), self.host, "9559"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                  text=True, env=env, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        self.q = queue.Queue(); p = self.p
        threading.Thread(target=lambda: [self.q.put(l.strip()) for l in p.stdout if l[:2] in ("R ", "E ")], daemon=True).start()
        r = self._answer(12)
        self.ok = r.startswith("R"); self.msg = "connected" if self.ok else r[2:] or "no answer"
        return self.ok

    def _answer(self, t=3.0):
        try: return self.q.get(timeout=t)
        except queue.Empty: return "E no answer from the robot"

    def _send(self, line, t=3.0):
        try: self.p.stdin.write(line + "\n"); self.p.stdin.flush()
        except (OSError, ValueError): self.close(); return "E link closed"
        r = self._answer(t)
        if r == "E no answer from the robot": self.close()
        return r

    def run(self):
        nxt_state = 0.0
        while True:
            time.sleep(0.05)
            with self.lock: host, cmds, self.cmds = self.host, self.cmds, []
            if not host: continue
            if not self.p and not self._start(): self.close(); time.sleep(1.0); continue
            for m in cmds:
                r = self._send("c " + m, 10); self.msg = f"{m}: {r[2:]}"[:120]
            v = self.vel
            r = self._send("v %.4f %.4f %.4f" % tuple(v))
            if r.startswith("E"): self.ok, self.msg = False, r[2:][:120]; continue
            self.ok = True
            if time.time() > nxt_state:
                nxt_state = time.time() + 1.0; r = self._send("c getState")
                if r.startswith("R"): self.state = r[2:]


# ------------------------------------------------------------------ game pad (XInput)
class XInputState(ctypes.Structure):
    _fields_ = [("packet", ctypes.c_uint32), ("buttons", ctypes.c_uint16), ("lt", ctypes.c_uint8), ("rt", ctypes.c_uint8),
                ("lx", ctypes.c_int16), ("ly", ctypes.c_int16), ("rx", ctypes.c_int16), ("ry", ctypes.c_int16)]


class Pad:
    A, B, Y = 0x1000, 0x2000, 0x8000
    def __init__(self):
        self.dll = None
        for n in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
            try: self.dll = ctypes.WinDLL(n); break
            except OSError: pass
        self.prev, self.name = 0, "no XInput"

    def read(self):
        """(velocity or None, newly pressed buttons) of the first connected pad."""
        if not self.dll: return None, 0
        s = XInputState()
        for i in range(4):
            if self.dll.XInputGetState(i, ctypes.byref(s)) == 0:
                self.name = f"pad {i + 1}"; dz = lambda x: 0.0 if abs(x) < 0.22 else (x - math.copysign(0.22, x)) / 0.78
                f = [dz(v / 32768) for v in (s.ly, s.lx, s.rx)]; new = s.buttons & ~self.prev; self.prev = s.buttons
                return (axes(f[0], -f[1], -f[2]) if any(f) else None), new
        self.name, self.prev = "no pad", 0
        return None, 0


# ------------------------------------------------------------------ Pelco-D (RS485)
class Pelco:
    """Receives Pelco-D frames (FF addr cmd1 cmd2 data1 data2 checksum) from a PTZ keyboard / joystick."""
    def __init__(self):
        self.s, self.buf, self.v, self.events, self.addr, self.n, self.err = None, b"", None, [], 0, 0, ""
        threading.Thread(target=self.run, daemon=True).start()

    def open(self, port, baud, addr):
        self.close(); self.addr = addr
        try:
            import serial
            self.s = serial.Serial(port, baud, timeout=0.05); self.err = f"{port} {baud} bd"
        except Exception as e: self.s, self.err = None, str(e)[:80]

    def close(self):
        if self.s:
            try: self.s.close()
            except Exception: pass
        self.s, self.v = None, None

    @staticmethod
    def decode(f):
        """7-byte frame -> ('move', velocity or None) / ('preset', n) / None."""
        if len(f) != 7 or f[0] != 0xFF or sum(f[1:6]) % 256 != f[6]: return None
        c1, c2, d1, d2 = f[2], f[3], f[4], f[5]
        if c2 == 0x07 and c1 == 0: return ("preset", d2)
        if c2 & 1: return None                                     # extended commands (bit 0 of cmd2)
        pan = (1.0 if d1 >= 0x40 else d1 / 0x3F) * ((c2 & 0x04 > 0) - (c2 & 0x02 > 0))     # left = Q
        tilt = (1.0 if d2 >= 0x40 else d2 / 0x3F) * ((c2 & 0x08 > 0) - (c2 & 0x10 > 0))    # up = W
        zoom = (c2 & 0x20 > 0) - (c2 & 0x40 > 0)                                             # tele = A
        return ("move", axes(tilt, zoom, pan) if pan or tilt or zoom else None)

    def run(self):
        while True:
            s = self.s
            if not s: time.sleep(0.1); continue
            try: self.buf += s.read(64)
            except Exception as e: self.err = str(e)[:80]; self.close(); continue
            while len(self.buf) >= 7:
                i = self.buf.find(b"\xff")
                if i < 0: self.buf = b""; break
                self.buf = self.buf[i:]
                if len(self.buf) < 7: break
                f, r = self.buf[:7], self.decode(self.buf[:7])
                if r is None: self.buf = self.buf[1:]; continue
                self.buf = self.buf[7:]
                if self.addr and f[1] != self.addr: continue
                self.n += 1
                if r[0] == "move": self.v = r[1]                   # held until the joystick sends the stop frame
                else: self.events.append(r[1])


# ------------------------------------------------------------------ window
dz = lambda x: 0.0 if abs(x) < DEAD else math.copysign((abs(x) - DEAD) / (1 - DEAD), x)
snap = lambda x: 0.0 if abs(x) < SNAP else x


class App:
    """The same controls as the phone page (robot/phone.py): square pad = W/S + Q/E, bar = A/D, hold buttons, speed 20-100 %."""
    S, BH, K = 250, 54, 26                                   # pad size, bar height, knob radius

    def __init__(self, root, host):
        self.root, self.link, self.pad, self.pelco = root, Link(), Pad(), Pelco()
        self.keys, self.held, self.pd, self.bar, self.stopped, self.speed = set(), [], None, None, False, 0.6
        root.title("NAO remote"); root.configure(bg=BG); root.resizable(False, False)
        top = tk.Frame(root, bg=BG); top.pack(fill="x", padx=14, pady=(12, 4))
        tk.Label(top, text="Robot", bg=BG, fg=DIM).pack(side="left")
        self.host = tk.StringVar(value=host)
        ip = tk.Entry(top, textvariable=self.host, width=16, bg=PAD, fg=FG, insertbackground=FG, relief="flat"); ip.pack(side="left", padx=6, ipady=2)
        ip.bind("<Return>", lambda e: self.connect()); ip.bind("<Escape>", lambda e: self.unfocus())
        self.btn(top, "Connect (9559)", self.connect, "#39414d").pack(side="left")
        self.led = tk.Label(top, text="not connected", bg=BG, fg=RED, font=("Segoe UI", 10, "bold")); self.led.pack(side="right")

        row = tk.Frame(root, bg=BG); row.pack(fill="x", padx=14, pady=2)
        self.btn(row, "START  (T)", lambda: self.cmd("start"), OK).pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.btn(row, "STAND UP  (U)", lambda: self.cmd("standUp"), "#39414d").pack(side="left", fill="x", expand=True, padx=3)
        self.stopb = self.btn(row, "STOP + sit  (X / space)", self.stop, RED); self.stopb.pack(side="left", fill="x", expand=True, padx=(3, 0))
        sp = tk.Frame(root, bg=BG); sp.pack(fill="x", padx=14, pady=(4, 2)); self.spb = []
        for k in range(1, 6):
            b = self.btn(sp, f"{20 * k}%  ({k})", lambda k=k: self.set_speed(k), "#39414d"); b.pack(side="left", fill="x", expand=True, padx=2); self.spb.append(b)
        self.set_speed(3)

        mid = tk.Frame(root, bg=BG); mid.pack(padx=14, pady=(6, 0))
        left = tk.Frame(mid, bg=BG); left.pack(side="left")
        S, K = self.S, self.K
        c = self.c = tk.Canvas(left, width=S, height=S, bg=PAD, highlightthickness=1, highlightbackground="#39414d", cursor="hand2"); c.pack()
        c.create_line(S / 2, 0, S / 2, S, fill="#2d343e"); c.create_line(0, S / 2, S, S / 2, fill="#2d343e")
        for x, y, t, a in ((S / 2, 10, "forward", "n"), (S / 2, S - 10, "back", "s"), (8, S / 2, "turn left", "w"), (S - 8, S / 2, "turn right", "e")):
            c.create_text(x, y, text=t, fill=DIM, anchor=a, font=("Segoe UI", 8))
        self.knob = c.create_oval(0, 0, 0, 0, fill=ACC, outline="")
        b = self.b = tk.Canvas(left, width=S, height=self.BH, bg=PAD, highlightthickness=1, highlightbackground="#39414d", cursor="hand2"); b.pack(pady=(8, 0))
        b.create_line(S / 2, 0, S / 2, self.BH, fill="#2d343e")
        b.create_text(8, self.BH / 2, text="step left", fill=DIM, anchor="w", font=("Segoe UI", 8))
        b.create_text(S - 8, self.BH / 2, text="step right", fill=DIM, anchor="e", font=("Segoe UI", 8))
        self.tknob = b.create_oval(0, 0, 0, 0, fill=ACC, outline="")
        self.place_pad(0, 0); self.place_bar(0)
        c.bind("<ButtonPress-1>", self.on_pad); c.bind("<B1-Motion>", self.on_pad); c.bind("<ButtonRelease-1>", lambda e: self.on_pad(None))
        b.bind("<ButtonPress-1>", self.on_bar); b.bind("<B1-Motion>", self.on_bar); b.bind("<ButtonRelease-1>", lambda e: self.on_bar(None))

        side = tk.Frame(mid, bg=BG); side.pack(side="left", fill="y", padx=(14, 0))
        kf = tk.Frame(side, bg=BG); kf.pack(fill="x"); self.kb = {}
        for i, k in enumerate("qweasd"):
            l = tk.Label(kf, text=k.upper(), bg="#39414d", fg="white", font=("Segoe UI", 14, "bold"), width=4, height=2, cursor="hand2")
            l.grid(row=i // 3, column=i % 3, padx=3, pady=3); self.kb[k] = l
            l.bind("<ButtonPress-1>", lambda e, k=k: self.hold(k)); l.bind("<ButtonRelease-1>", lambda e, k=k: self.release(k))
        tk.Label(side, text="W/S + Q/E = curve", bg=BG, fg=DIM, font=("Segoe UI", 8)).pack()
        pf = tk.LabelFrame(side, text="Pelco-D (RS485)", bg=BG, fg=DIM); pf.pack(fill="x", pady=(10, 0))
        self.port, self.baud, self.addr = tk.StringVar(), tk.StringVar(value="2400"), tk.StringVar(value="0")
        self.ports = ttk.Combobox(pf, textvariable=self.port, width=9, postcommand=self.list_ports, state="readonly"); self.ports.grid(row=0, column=0, padx=3, pady=2)
        ttk.Combobox(pf, textvariable=self.baud, values=["2400", "4800", "9600", "19200"], width=6, state="readonly").grid(row=0, column=1, padx=3)
        tk.Label(pf, text="address (0 = any)", bg=BG, fg=DIM, font=("Segoe UI", 8)).grid(row=1, column=0, sticky="e")
        tk.Spinbox(pf, from_=0, to=255, textvariable=self.addr, width=5, state="readonly").grid(row=1, column=1, padx=3)
        self.btn(pf, "Open", self.open_pelco, "#39414d").grid(row=2, column=0, columnspan=2, sticky="ew", padx=3, pady=3)
        for w in pf.winfo_children():                                            # list fields only: the keyboard stays with driving
            if not isinstance(w, (tk.Label, tk.Button)): w.bind("<FocusIn>", lambda e: self.root.after(1, self.unfocus))
        self.list_ports()

        self.vel = tk.Label(root, bg=BG, fg=FG, font=("Consolas", 11)); self.vel.pack(pady=(8, 0))
        self.src = tk.Label(root, bg=BG, fg=DIM); self.src.pack()
        self.st = tk.Label(root, bg=BG, fg=DIM, wraplength=520, justify="left", font=("Segoe UI", 8)); self.st.pack(padx=14, pady=(2, 10), fill="x")
        root.bind("<KeyPress>", self.key_down); root.bind("<KeyRelease>", self.key_up)
        root.bind_all("<<ComboboxSelected>>", lambda e: self.unfocus(), add="+")
        root.bind_all("<ButtonPress>", self.click, add="+")                      # a click outside the address field gives the keys back to driving
        root.bind("<FocusOut>", lambda e: self.release_all())
        root.protocol("WM_DELETE_WINDOW", self.close)
        if host: self.link.connect(host)
        self.tick()

    def btn(self, parent, text, cmd, bg):
        return tk.Button(parent, text=text, command=cmd, bg=bg, fg="white", activebackground=bg, activeforeground="white", relief="flat",
                         font=("Segoe UI", 10, "bold"), takefocus=0)

    def list_ports(self):
        try:
            import serial.tools.list_ports as L
            v = [p.device for p in L.comports()]
        except ImportError: v = ["(pip install pyserial)"]
        self.ports["values"] = v
        if v and not self.port.get(): self.port.set(v[0])

    def unfocus(self): self.root.focus_set()

    def click(self, e):
        if not isinstance(e.widget, tk.Entry) or isinstance(e.widget, tk.Spinbox): self.unfocus()

    def connect(self): self.link.connect(self.host.get()); self.unfocus()

    def open_pelco(self):
        self.unfocus()
        try: self.pelco.open(self.port.get(), int(self.baud.get()), int(self.addr.get()))
        except ValueError: self.pelco.err = "bad baud rate or address"

    def set_speed(self, k):
        self.speed = k / 5
        for i, b in enumerate(self.spb): b.config(bg=ACC if i == k - 1 else "#39414d", activebackground=ACC if i == k - 1 else "#39414d")

    def cmd(self, m):
        if m in ("start", "standUp"): self.rearm()
        self.link.call(m)

    def release_all(self):
        self.keys.clear(); self.held = []; self.on_pad(None); self.on_bar(None); self.paint_keys()

    def stop(self):
        self.stopped = True; self.release_all(); self.pelco.v = None; self.link.vel = [0.0, 0.0, 0.0]; self.link.call("stop")
        self.stopb.config(text="STOPPED (T = start again)")

    def rearm(self):
        self.stopped = False; self.stopb.config(text="STOP + sit  (X / space)")

    def key_down(self, e):
        k = e.keysym.lower()
        if isinstance(e.widget, tk.Entry) and not isinstance(e.widget, tk.Spinbox) and str(e.widget.focus_get()) == str(e.widget): return      # typing the address
        if k in KEYMAP: self.keys.add(k)
        elif k in "12345" and len(k) == 1: self.set_speed(int(k))
        elif k == "t": self.cmd("start")
        elif k == "u": self.cmd("standUp")
        elif k in ("x", "space"): self.stop()

    def key_up(self, e): self.keys.discard(e.keysym.lower())

    # on-screen buttons: only the pairs of a curve combine (W/S with Q/E), any other new button replaces the held one
    def hold(self, k):
        g = next((i for i, c in enumerate(CURVE) if k in c), -1)              # A/D belong to no curve: they always replace
        pair = g >= 0 and len(self.held) == 1 and self.held[0] in CURVE[1 - g]
        self.held = self.held + [k] if pair else [k]; self.paint_keys()

    def release(self, k): self.held = [h for h in self.held if h != k]; self.paint_keys()

    def paint_keys(self):
        for k, l in self.kb.items(): l.config(bg=ACC if k in self.held else "#39414d")

    # pad (W/S + Q/E) and bar (A/D): snapping near the centre lines = exactly straight / turn in place, the knob shows it
    def place_pad(self, x, y):
        S, K = self.S, self.K; cx, cy = S / 2 * (1 + x), S / 2 * (1 - y)
        self.c.coords(self.knob, cx - K, cy - K, cx + K, cy + K)

    def place_bar(self, x):
        S, K, H = self.S, self.K * 0.8, self.BH; cx = S / 2 * (1 + x)
        self.b.coords(self.tknob, cx - K, H / 2 - K, cx + K, H / 2 + K)

    def on_pad(self, e):
        if e is None: self.pd = None; self.place_pad(0, 0); return
        cl = lambda v: min(1.0, max(-1.0, v))
        x, y = snap(cl(e.x / self.S * 2 - 1)), snap(cl(1 - e.y / self.S * 2))
        self.pd = (x, y); self.place_pad(x, y)

    def on_bar(self, e):
        if e is None: self.bar = None; self.place_bar(0); return
        x = min(1.0, max(-1.0, e.x / self.S * 2 - 1)); self.bar = x; self.place_bar(x)

    def tick(self):
        g = self.speed
        pv, new = self.pad.read()
        if new & Pad.A: self.cmd("start")
        if new & Pad.Y: self.cmd("standUp")
        if new & Pad.B: self.stop()
        while self.pelco.events:
            n = self.pelco.events.pop(0)
            {1: lambda: self.cmd("start"), 2: self.stop, 3: lambda: self.cmd("standUp")}.get(n, lambda: None)()
        v, src, keys = [0.0, 0.0, 0.0], "-", None
        if self.keys: keys, src = self.keys, "keyboard " + "".join(sorted(self.keys)).upper()
        elif self.held: keys, src = self.held, "buttons " + "".join(self.held).upper()
        elif self.pd or self.bar is not None:
            f, t = (dz(self.pd[1]), dz(self.pd[0])) if self.pd else (0.0, 0.0)
            s = dz(self.bar) if self.bar is not None else 0.0
            v, src = [x * g for x in axes(f, -s, -t)], "pad" + (" + bar" if self.bar is not None else "") if self.pd else "bar"
        elif pv: v, src = [x * g for x in pv], self.pad.name
        elif self.pelco.v: v, src = [x * g for x in self.pelco.v], "Pelco-D"
        if keys:                                    # the robot walks only if |vx|+|vy|+0.25|wz| >= 0.03: a held key gives at least KEY_MIN
            v = clip([sum(KEYMAP[k][i] for k in keys) * g for i in range(3)])
            v = [0.0 if x == 0 else (x if abs(x) >= KEY_MIN[i] else math.copysign(KEY_MIN[i], x)) for i, x in enumerate(v)]
        if self.stopped: v = [0.0, 0.0, 0.0]
        self.link.vel = v
        ok = self.link.ok; s = self.link.state.split("|")[0].strip()
        self.led.config(text=(s or "connected") if ok else "not connected", fg=OK if ok and ("running" in s or "ready" in s or not s) else (RED if not ok or "LIMP" in s or "ERROR" in s else ACC))
        self.vel.config(text="vx %+.2f m/s   vy %+.2f m/s   wz %+.2f rad/s   %s" % (*(x + 0.0 for x in v), "STOPPED" if self.stopped else "%d%%" % round(g * 100)))
        self.src.config(text=f"source: {src}   |   {self.pad.name}   |   Pelco-D: {self.pelco.err or 'closed'}, frames {self.pelco.n}")
        self.st.config(text=self.link.msg + ("\n" + self.link.state[:300] if self.link.state else ""))
        self.root.after(50, self.tick)

    def close(self):
        self.link.vel = [0.0, 0.0, 0.0]; time.sleep(0.15); self.link.close(); self.pelco.close(); self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk(); App(root, sys.argv[1] if len(sys.argv) > 1 else ""); root.mainloop()
