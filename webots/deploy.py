"""Installs a trained policy in Webots and in the simulated NAOqi:
  python webots/deploy.py runs/x/model.pt             # network only (about 10 s)
  python webots/deploy.py runs/x/model.pt --module    # also rebuilds the bridge and the RLWalk module (VC++ 2010)
Close Webots with a *_naoqi world first (NAOqi keeps the DLL files open)."""
import pathlib, shutil, subprocess, sys

H = pathlib.Path(__file__).resolve().parent; R = H.parent; sys.path.insert(0, str(R))
from nao.export import export


def main():
    src = export(sys.argv[1], "webots").parent; zig = [sys.executable, "-m", "ziglang"]; pol = [str(src / "nao_policy.c")]; run = lambda *a: subprocess.check_call([*zig, *map(str, a)])
    # 64-bit core for the nao_rl controller
    run("cc", "-O3", "-std=gnu99", "-c", *pol, "-o", src / "np.o")
    run("c++", "-O2", "-DRLWALK_TEST", "-shared", R / "rlwalk/core.cpp", src / "np.o", "-o", src / "core.dll")
    # 32-bit network (Atom core, as on the robot) for the module in NAOqi
    run("cc", "-target", "x86-windows-gnu", "-mcpu=bonnell", "-O3", "-std=gnu99", "-shared", *pol, "-o", src / "nao_policy32.dll")
    sdk = H / "naoqi/sdk"
    if not (sdk / "bin").exists(): print("no NAOqi simulator SDK in webots/naoqi/sdk: only the worlds without NAOqi are ready (see docs/webots.md)"); (src / "source.txt").write_text(sys.argv[1]); return
    shutil.copy(src / "nao_policy32.dll", sdk / "bin")
    ini = sdk / "etc/naoqi/autoload.ini"                                     # a lighter NAOqi: only the modules RLWalk needs
    if not (sdk / "etc/naoqi/autoload.ini.orig").exists(): shutil.copy(ini, sdk / "etc/naoqi/autoload.ini.orig")
    shutil.copy(H / "naoqi/autoload.ini", ini)
    if "--module" in sys.argv or not (sdk / "lib/naoqi/rlwalk.dll").exists():
        subprocess.check_call(["cmd", "/c", str(H / "naoqi/build.bat")]); shutil.copy(H / "naoqi/out/rlwalk.dll", sdk / "lib/naoqi")
    (src / "source.txt").write_text(sys.argv[1]); print("installed:", sys.argv[1])


if __name__ == "__main__": main()
