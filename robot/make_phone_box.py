"""Builds robot/phone_box.py (the phone remote as a Choregraphe Python box, in Choregraphe's MyClass template) from robot/phone.py:

  python robot/make_phone_box.py

The page (HTML/JS) is taken from robot/phone.py, so both versions always show the same remote."""
import ast, pathlib

H = pathlib.Path(__file__).resolve().parent
tree = ast.parse((H / "phone.py").read_text(encoding="utf8"))
PAGE = next(n.value.value for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "PAGE")
assert '"""' not in PAGE and "\\" not in PAGE.replace("\\u00b0", "")

BOX = '''class MyClass(GeneratedClass):
    """Phone remote for RLWalk (iPhone, Android): while the box runs, the robot serves the page http://<robot>:8090.
    Built from robot/phone.py by robot/make_phone_box.py - edit those, not this file. Paste the whole file as the box script
    (box: inputs onStart / onStop, output onStopped). The page sends the velocity 10 times/s over UDP 17005 to the module;
    a locked phone or lost Wi-Fi = the robot stops walking within 0.5 s and keeps its balance."""
    HTTP_PORT, UDP_PORT = 8090, 17005
    LO, HI = (-0.12, -0.07, -0.6), (0.30, 0.07, 0.6)
    PAGE = u"""%s"""

    def __init__(self):
        GeneratedClass.__init__(self)
        self.srv = None

    def onLoad(self):
        import socket, threading
        self.socket, self.threading = socket, threading
        self.srv = None
        self.sock = None
        self.lock = threading.Lock()
        self.seq = 0
        self.state = {"state": "?", "tilt": None, "battery": None, "motor": None, "used": [0, 0, 0]}
        self.t_state = 0.0
        self.line = ""

    def onUnload(self):
        srv, self.srv = self.srv, None
        if srv is not None:
            self.send([0, 0, 0], 0)                    # stand still (not STOP: the robot keeps standing under the policy)
            srv.shutdown()
            srv.server_close()
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def onInput_onStart(self):
        if self.srv is not None:
            return
        import json, time
        from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
        from SocketServer import ThreadingMixIn
        from urlparse import urlparse, parse_qs
        box = self
        self.sock = self.socket.socket(self.socket.AF_INET, self.socket.SOCK_DGRAM)
        self.sock.settimeout(0.0)
        self.seq = int(time.time() * 1000)
        manifest = json.dumps({"name": "NAO RLWalk", "short_name": "NAO", "display": "standalone", "start_url": "/",
                               "background_color": "#15181d", "theme_color": "#15181d"})

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):
                pass

            def reply(self, body, ctype):
                body = body.encode("utf8") if not isinstance(body, bytes) else body
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                u = urlparse(self.path)
                q = dict((k, v[0]) for k, v in parse_qs(u.query).items())
                try:
                    if u.path in ("/", "/index.html"):
                        return self.reply(box.PAGE, "text/html; charset=utf-8")
                    if u.path == "/manifest.json":
                        return self.reply(manifest, "application/manifest+json")
                    if u.path == "/c":
                        s = int(q.get("s", "0"))
                        st = box.send([q.get("x", 0), q.get("y", 0), q.get("w", 0)], s if s in (0, 1, 2) else 0)
                        return self.reply(json.dumps(st), "application/json")
                    if u.path == "/call" and q.get("m") in ("start", "standUp"):
                        box.background(q["m"])
                        return self.reply("{}", "application/json")
                except (ValueError, TypeError):
                    pass
                self.send_response(404)
                self.send_header("Content-Length", "0")
                self.end_headers()

        class Server(ThreadingMixIn, HTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        try:
            self.srv = Server(("", self.HTTP_PORT), Handler)
        except self.socket.error as e:
            self.logger.error("phone remote: port %%d busy (is robot/phone.py already running over ssh?): %%s" %% (self.HTTP_PORT, e))
            self.onStopped()
            return
        t = self.threading.Thread(target=self.srv.serve_forever)
        t.daemon = True
        t.start()
        self.logger.info("phone remote: http://<robot address>:%%d" %% self.HTTP_PORT)

    def onInput_onStop(self):
        self.onUnload() #it is recommended to reuse the clean-up as the box is stopped
        self.onStopped() #activate the output of the box

    def send(self, v, stop):
        """Velocity -> UDP packet for the module (STOP 5 times); the module's answer -> state for the page."""
        import time
        v = [min(self.HI[i], max(self.LO[i], float(v[i]))) for i in range(3)]
        with self.lock:
            for _ in range(5 if stop == 1 else 1):
                self.seq += 1
                try:
                    self.sock.sendto(("NRL1 %%d %%.4f %%.4f %%.4f %%d" %% (self.seq, v[0], v[1], v[2], stop)).encode(), ("127.0.0.1", self.UDP_PORT))
                except (self.socket.error, AttributeError):
                    pass
            try:
                while True:
                    p = self.sock.recvfrom(256)[0].decode("ascii", "replace").split()
                    if len(p) == 9 and p[0] == "NRL1":
                        self.state.update(state=p[1], used=[float(x) for x in p[2:5]], tilt=float(p[5]), battery=float(p[6]) * 100, motor=float(p[7]))
                        self.t_state = time.time()
            except (self.socket.error, ValueError, AttributeError):
                pass
        s = dict(self.state)
        s["age"] = round(time.time() - self.t_state, 1) if self.t_state else None
        s["line"] = self.line
        return s

    def call(self, method):
        """RLWalk.<method>(): qi session of the behavior, then ALProxy.call, then qicli. ALProxy's own attribute lookup does not
        find RLWalk's methods (NAOqi 2.1 answers with an error that is only the method name: 'start')."""
        import subprocess
        errs = []
        try:
            return " ".join(str(getattr(self.session().service("RLWalk"), method)()).split())
        except Exception as e:
            errs.append("qi: " + " ".join(str(e).split()))
        try:
            return " ".join(str(ALProxy("RLWalk").call(method)).split())
        except Exception as e:
            errs.append("ALProxy: " + " ".join(str(e).split()))
        try:
            p = subprocess.Popen(["qicli", "call", "RLWalk." + method], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            out = " ".join(p.communicate()[0].decode("utf8", "replace").split())
            if p.returncode == 0:
                return out
            errs.append("qicli: " + out)
        except Exception as e:
            errs.append("qicli: " + " ".join(str(e).split()))
        return "error: " + " | ".join(errs)

    def background(self, method):
        """RLWalk.start / standUp through NAOqi, without blocking the page."""
        def run():
            r = self.call(method)
            if r.startswith("error"):
                self.logger.error("phone remote: RLWalk.%%s failed: %%s" %% (method, r))
            self.line = "%%s -> %%s" %% (method, r[:600])
        self.line = method + " ..."
        self.threading.Thread(target=run).start()
'''

(H / "phone_box.py").write_text(BOX % PAGE, encoding="utf8", newline="\n")
print("written", H / "phone_box.py")
