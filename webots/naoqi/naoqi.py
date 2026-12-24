"""Starts the simulated NAOqi 2.1.4 with the RLWalk module:  python webots/naoqi/naoqi.py   (quit: Ctrl+C)"""
import os, pathlib, socket, subprocess, sys
H = pathlib.Path(__file__).resolve().parent; S, U = H / "sdk", str(H / "home")


def env():
    e = dict(os.environ, USERPROFILE=U, HOME=U, APPDATA=U, LOCALAPPDATA=U); e["PATH"] = f"{S / 'bin'};{S / 'lib'};" + e["PATH"]; return e


def consent():
    """Simulation only: consent to switching off the Fall Manager, the same preference as robot/fall_manager.py writes on the robot."""
    sys.path.insert(0, str(H.parents[1] / "robot")); import fall_manager as F
    p = S / "etc/naoqi/ALMotion.xml"; t = p.read_text()                        # on Windows NAOqi reads it here, not in the home folder
    if F.current(t) != "true": p.write_text(F.edit(t, "true"))


def start(port=9559, **kw):
    consent(); return subprocess.Popen([str(H / "out/bridge.exe"), S.as_posix(), str(port)], env=env(), cwd=str(H), **kw)
def stop(p):
    socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(b"stop", ("127.0.0.1", 17011))
    try: p.wait(15)
    except subprocess.TimeoutExpired: subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True)
    cleanup()


def cleanup():
    """Ends only processes from our own sdk folder (naoqi-bin and hal sometimes stay behind)."""
    subprocess.run(["powershell", "-NoProfile", "-Command", f"Get-Process naoqi-bin,hal -ErrorAction SilentlyContinue | Where-Object {{ $_.Path -like '{S}*' }} | Stop-Process -Force"], capture_output=True)
def qicli(*a, t=40):
    r = subprocess.run([str(S / "bin/qicli.exe"), "--qi-url", "tcp://127.0.0.1:9559", *a], env=env(), capture_output=True, text=True, timeout=t, errors="replace"); return (r.stdout + r.stderr).strip()


if __name__ == "__main__":
    p = start()
    try: p.wait()
    except KeyboardInterrupt: stop(p)
