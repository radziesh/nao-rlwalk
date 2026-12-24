class MyClass(GeneratedClass):
    """Phone remote for RLWalk (iPhone, Android): while the box runs, the robot serves the page http://<robot>:8090.
    Built from robot/phone.py by robot/make_phone_box.py - edit those, not this file. Paste the whole file as the box script
    (box: inputs onStart / onStop, output onStopped). The page sends the velocity 10 times/s over UDP 17005 to the module;
    a locked phone or lost Wi-Fi = the robot stops walking within 0.5 s and keeps its balance."""
    HTTP_PORT, UDP_PORT = 8090, 17005
    LO, HI = (-0.12, -0.07, -0.6), (0.30, 0.07, 0.6)
    PAGE = u"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent"><meta name="apple-mobile-web-app-title" content="NAO">
<link rel="manifest" href="/manifest.json"><title>NAO RLWalk</title>
<style>
:root{--bg:#15181d;--pad:#22272f;--fg:#e8ebf0;--dim:#8b94a3;--acc:#4c9dff;--red:#e5484d;--ok:#3dbf7a}
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%;background:var(--bg);color:var(--fg);font:15px -apple-system,system-ui,sans-serif;overflow:hidden;touch-action:none}
body{display:flex;flex-direction:column;gap:10px;padding:max(10px,env(safe-area-inset-top)) max(10px,env(safe-area-inset-right)) max(10px,env(safe-area-inset-bottom)) max(10px,env(safe-area-inset-left))}
#bar{display:flex;align-items:center;gap:8px;font-size:13px;color:var(--dim);min-height:20px}
#dot{width:10px;height:10px;border-radius:50%;background:var(--red);flex:none}
#st{color:var(--fg);font-weight:600}
#line{font-size:12px;color:var(--dim);white-space:normal;word-break:break-word;max-height:7.5em;overflow-y:auto;min-height:15px}
.row{display:flex;gap:8px}
button{flex:1;border:0;border-radius:12px;padding:13px 4px;font:600 15px -apple-system,system-ui,sans-serif;color:var(--fg);background:var(--pad);touch-action:none}
button.on{background:var(--acc)}
#start{background:var(--ok)} #stop{background:var(--red);flex:1.4}
#main{flex:1;display:flex;gap:12px;min-height:0}
#left{flex:1;display:flex;flex-direction:column;gap:10px;min-width:0}
#padbox{flex:1;display:flex;align-items:center;justify-content:center;min-height:0}
#pad{position:relative;background:var(--pad);border-radius:16px;touch-action:none}
#pad:before,#pad:after{content:"";position:absolute;background:#2f3640}
#pad:before{left:50%;top:6%;bottom:6%;width:1px} #pad:after{top:50%;left:6%;right:6%;height:1px}
#knob,#tknob{position:absolute;width:56px;height:56px;margin:-28px 0 0 -28px;border-radius:50%;background:var(--acc);opacity:.9;pointer-events:none}
#turn{position:relative;height:64px;background:var(--pad);border-radius:16px;touch-action:none}
#tknob{top:50%}
.lab{position:absolute;font-size:11px;color:var(--dim);pointer-events:none}
#keys{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
#keys button{padding:16px 0;font-size:18px}
#vel{font:12px ui-monospace,Menlo,monospace;color:var(--dim);text-align:center}
@media (orientation:landscape){#main{flex-direction:row} #left{flex:1.3} #side{width:42%;display:flex;flex-direction:column;gap:10px;justify-content:flex-end}}
@media (orientation:portrait){#main{flex-direction:column} #side{display:flex;flex-direction:column;gap:10px}}
</style></head><body>
<div id="bar"><div id="dot"></div><span id="st">connecting...</span><span id="info"></span></div>
<div class="row"><button id="start">START</button><button id="up">STAND UP</button><button id="stop">STOP</button></div>
<div class="row" id="speed"></div>
<div id="main">
 <div id="left">
  <div id="padbox"><div id="pad"><span class="lab" style="left:50%;top:4px;transform:translateX(-50%)">forward</span><span class="lab" style="left:6px;top:50%;transform:translateY(-50%)">turn left</span><span class="lab" style="right:6px;top:50%;transform:translateY(-50%)">turn right</span><span class="lab" style="left:50%;bottom:4px;transform:translateX(-50%)">back</span><div id="knob" style="left:50%;top:50%"></div></div></div>
  <div id="turn"><span class="lab" style="left:10px;top:50%;transform:translateY(-50%)">step left</span><span class="lab" style="right:10px;top:50%;transform:translateY(-50%)">step right</span><div id="tknob" style="left:50%"></div></div>
 </div>
 <div id="side">
  <div id="keys"><button data-k="q">Q</button><button data-k="w">W</button><button data-k="e">E</button><button data-k="a">A</button><button data-k="s">S</button><button data-k="d">D</button></div>
  <div id="vel"></div><div id="line"></div>
 </div>
</div>
<script>
"use strict";
const LO=[-0.12,-0.07,-0.6], HI=[0.30,0.07,0.6], KEY_MIN=[0.04,0.04,0.16], DEAD=0.12;
const KEYMAP={w:[HI[0],0,0],s:[LO[0],0,0],a:[0,HI[1],0],d:[0,LO[1],0],q:[0,0,HI[2]],e:[0,0,LO[2]]};
const CURVE=[["w","s"],["q","e"]];
let speed=0.6, stop=0, held=[], pad=null, turn=null, ok=false, busy=false, lastOk=0;
const $=id=>document.getElementById(id), clip=v=>v.map((x,i)=>Math.min(HI[i],Math.max(LO[i],x)));
const dz=x=>Math.abs(x)<DEAD?0:Math.sign(x)*(Math.abs(x)-DEAD)/(1-DEAD);
// speed 20-100 %
for(let k=1;k<=5;k++){const b=document.createElement("button");b.textContent=(k*20)+"%";b.onpointerdown=e=>{e.preventDefault();speed=k/5;mark()};$("speed").appendChild(b)}
function mark(){[...$("speed").children].forEach((b,i)=>b.classList.toggle("on",Math.abs(speed-(i+1)/5)<1e-6))}
mark();
function velocity(){
  let v=[0,0,0];
  if(held.length){                                      // buttons: like the keys, each axis at least KEY_MIN
    held.forEach(k=>KEYMAP[k].forEach((x,i)=>v[i]+=x*speed));
    v=v.map((x,i)=>x===0?0:(Math.abs(x)>=KEY_MIN[i]?x:Math.sign(x)*KEY_MIN[i]));
  }else{
    const f=pad?dz(pad[1]):0, t=pad?dz(pad[0]):0, s=turn!==null?dz(turn):0;    // pad: W/S and Q/E, bottom bar: A/D
    v=[f*(f>0?HI[0]:-LO[0])*speed, -s*HI[1]*speed, -t*HI[2]*speed];
  }
  return clip(v);
}
// square pad and turn bar, multi-touch
function drag(el,cb){
  let id=null;
  const at=e=>{const r=el.getBoundingClientRect();return[(e.clientX-r.left)/r.width*2-1,(e.clientY-r.top)/r.height*2-1].map(x=>Math.max(-1,Math.min(1,x)))};
  el.addEventListener("pointerdown",e=>{e.preventDefault();if(id!==null)return;id=e.pointerId;el.setPointerCapture(id);cb(at(e))});
  el.addEventListener("pointermove",e=>{if(e.pointerId===id)cb(at(e))});
  const up=e=>{if(e.pointerId===id){id=null;cb(null)}};
  el.addEventListener("pointerup",up);el.addEventListener("pointercancel",up);el.addEventListener("lostpointercapture",up);
}
// snapping: near the vertical centre line = exactly straight (no turn), near the horizontal one = turn in place; the knob shows it
const SNAP=0.1, snap=x=>Math.abs(x)<SNAP?0:x;
drag($("pad"),p=>{if(p)p=[snap(p[0]),snap(p[1])];pad=p?[p[0],-p[1]]:null;const k=$("knob");k.style.left=(50+(p?p[0]:0)*50)+"%";k.style.top=(50+(p?p[1]:0)*50)+"%"});
drag($("turn"),p=>{turn=p?p[0]:null;$("tknob").style.left=(50+(p?p[0]:0)*50)+"%"});
// hold buttons: only the pairs of a curve combine (W/S with Q/E), any other new button replaces the held one
document.querySelectorAll("#keys button").forEach(b=>{
  const k=b.dataset.k;
  b.addEventListener("pointerdown",e=>{e.preventDefault();b.setPointerCapture(e.pointerId);
    const g=CURVE.findIndex(c=>c.includes(k));            // A/D belong to no curve: they always replace
    const pair=g>=0&&held.length===1&&CURVE[1-g].includes(held[0]);
    held=pair?held.concat([k]):[k];
    document.querySelectorAll("#keys button").forEach(x=>x.classList.toggle("on",held.includes(x.dataset.k)))});
  const up=e=>{held=held.filter(h=>h!==k);b.classList.remove("on")};
  b.addEventListener("pointerup",up);b.addEventListener("pointercancel",up);b.addEventListener("lostpointercapture",up);
});
function size(){const box=$("padbox").getBoundingClientRect(),s=Math.max(120,Math.min(box.width,box.height));$("pad").style.width=$("pad").style.height=s+"px"}
addEventListener("resize",size);size();
// commands
function callM(m){fetch("/call?m="+m,{cache:"no-store"}).catch(()=>{})}
$("start").onpointerdown=e=>{e.preventDefault();stop=0;held=[];callM("start")};
$("up").onpointerdown=e=>{e.preventDefault();stop=0;callM("standUp")};
$("stop").onpointerdown=e=>{e.preventDefault();stop=1;held=[];send(true)};
document.addEventListener("visibilitychange",()=>{if(document.hidden){held=[];pad=null;turn=null}});   // locked screen / app switch: stand still
// 10 times/s; the module stands still 0.5 s after the last packet
async function send(force){
  if(busy&&!force)return; busy=true;
  const v=stop?[0,0,0]:velocity(), ctl=new AbortController(), to=setTimeout(()=>ctl.abort(),400);
  $("vel").textContent="vx "+v[0].toFixed(2)+"  vy "+v[1].toFixed(2)+"  wz "+v[2].toFixed(2)+"  "+(stop?"STOPPED":Math.round(speed*100)+"%");
  try{
    const r=await fetch("/c?x="+v[0].toFixed(4)+"&y="+v[1].toFixed(4)+"&w="+v[2].toFixed(4)+"&s="+stop,{cache:"no-store",signal:ctl.signal});
    const s=await r.json(); ok=true; lastOk=Date.now();
    const fresh=s.age!==null&&s.age<1.5;
    $("dot").style.background=fresh?"var(--ok)":"#d9a520";
    $("st").textContent=fresh?s.state:"module not answering";
    $("info").textContent=fresh?("tilt "+s.tilt+"\u00b0  battery "+Math.round(s.battery)+"%  motor "+s.motor+"\u00b0C"):"";
    $("line").textContent=s.line||"";
  }catch(e){ if(Date.now()-lastOk>1000){ok=false;$("dot").style.background="var(--red)";$("st").textContent="no connection to the robot";$("info").textContent=""} }
  finally{clearTimeout(to);busy=false}
}
setInterval(send,100);
</script></body></html>
"""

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
            self.logger.error("phone remote: port %d busy (is robot/phone.py already running over ssh?): %s" % (self.HTTP_PORT, e))
            self.onStopped()
            return
        t = self.threading.Thread(target=self.srv.serve_forever)
        t.daemon = True
        t.start()
        self.logger.info("phone remote: http://<robot address>:%d" % self.HTTP_PORT)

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
                    self.sock.sendto(("NRL1 %d %.4f %.4f %.4f %d" % (self.seq, v[0], v[1], v[2], stop)).encode(), ("127.0.0.1", self.UDP_PORT))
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
                self.logger.error("phone remote: RLWalk.%s failed: %s" % (method, r))
            self.line = "%s -> %s" % (method, r[:600])
        self.line = method + " ..."
        self.threading.Thread(target=run).start()
