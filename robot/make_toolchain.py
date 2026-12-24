"""Prepares toolchain/nao: everything robot/build_robot.py needs to cross-compile the RLWalk module for NAO V5 (NAOqi 2.1.4.13) on Windows.

  python robot/make_toolchain.py --sdk naoqi-sdk-2.1.4.13-linux64.tar.gz --robot-libs robot_libs.tar.gz [--out toolchain/nao]

  toolchain/nao/include        NAOqi C++ headers (alcommon, alproxies, qi, boost 1.55 ...) from the NAOqi C++ SDK 2.1.4.13 for Linux
  toolchain/nao/lib            NAOqi and boost shared libraries copied from YOUR robot (the module links against exactly what the robot has)
  toolchain/nao/sysroot        glibc / libstdc++ 4.4 headers and start files from Debian 6 "squeeze" i386 (downloaded from archive.debian.org),
                               plus the robot's own libc, libm, libpthread, libdl, librt, libgcc_s and libstdc++

--robot-libs is a .tar.gz or a folder with the robot libraries; make it on the robot with the command in docs/robot.md
(it collects the files listed in ROBOT_LIBS from /lib and /usr/lib). The compiler itself is clang/lld from the ziglang pip package.
"""
import argparse, io, pathlib, shutil, sys, tarfile, urllib.request

R = pathlib.Path(__file__).resolve().parents[1]
DEBIAN = "http://archive.debian.org/debian/pool/main/"
DEBS = ["g/gcc-4.4/gcc-4.4_4.4.5-8_i386.deb", "g/gcc-4.4/libstdc++6-4.4-dev_4.4.5-8_i386.deb",
        "e/eglibc/libc6-dev_2.11.3-4_i386.deb", "l/linux-2.6/linux-libc-dev_2.6.32-48squeeze6_i386.deb"]
# robot file (SONAME) -> name in the toolchain
NAOQI = ["alcommon", "alerror", "almemoryfastaccess", "alparammanager", "alproxies", "alserial", "alsoap", "althread", "alvalue",
         "qi", "qimessaging", "qitype", "rttools"]
BOOST = ["chrono", "date_time", "filesystem", "locale", "program_options", "regex", "signals", "system", "thread"]
ROBOT_LIBS = {**{f"lib{n}.so": ("lib", f"lib{n}.so") for n in NAOQI},
              **{f"libboost_{n}.so.1.55.0": ("lib", f"libboost_{n}.so") for n in BOOST},
              **{s: ("sysroot/lib", s.split(".so")[0] + ".so") for s in
                 ("libc.so.6", "libm.so.6", "libpthread.so.0", "libdl.so.2", "librt.so.1", "libgcc_s.so.1", "libstdc++.so.6")}}


def deb_data(raw):
    """The data.tar.* member of a .deb (an 'ar' archive)."""
    assert raw[:8] == b"!<arch>\n"; i = 8
    while i < len(raw):
        name, size = raw[i:i + 16].decode().strip().rstrip("/"), int(raw[i + 48:i + 58]); body = raw[i + 60:i + 60 + size]
        if name.startswith("data.tar"): return tarfile.open(fileobj=io.BytesIO(body))
        i += 60 + size + (size & 1)
    raise ValueError("no data.tar in the .deb")


def extract(tar, out, pick):
    """Regular files and symlinks (as copies) for which pick(path) gives a destination path relative to out."""
    members = {m.name.lstrip("./"): m for m in tar.getmembers()}
    def resolve(m, depth=0):
        while m.issym() and depth < 20:
            t = m.linkname
            p = t.lstrip("/") if t.startswith("/") else str(pathlib.PurePosixPath(m.name.lstrip("./")).parent / t)
            parts = []
            for x in p.split("/"):
                if x == "..": parts and parts.pop()
                elif x not in ("", "."): parts.append(x)
            m = members.get("/".join(parts)); depth += 1
            if m is None: return None
        return m
    n = 0
    for name, m in members.items():
        d = pick(name)
        if not d or m.isdir(): continue
        f = resolve(m)
        if f is None or not f.isfile(): continue
        p = out / d; p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(tar.extractfile(f).read()); n += 1
    return n


def headers_and_startfiles(out, cache):
    S = out / "sysroot"
    for d in DEBS:
        f = cache / pathlib.Path(d).name
        if not f.exists(): print("downloading", f.name); urllib.request.urlretrieve(DEBIAN + d, f)
        tar = deb_data(f.read_bytes())
        def pick(p):
            if p.startswith("usr/include/"): return "sysroot/include/" + p[len("usr/include/"):]
            if p.startswith("usr/lib/gcc/i486-linux-gnu/4.4/") and p.count("/") == 5 and p.endswith((".o", "libgcc.a")): return "sysroot/lib/" + p.rsplit("/", 1)[1]
            if p.startswith("usr/lib/") and p.count("/") == 2 and (p.endswith(".o") or p.endswith("libc_nonshared.a")): return "sysroot/lib/" + p.rsplit("/", 1)[1]
        print(f"{f.name}: {extract(tar, out, pick)} files")
    for x in ("crti.o", "crtn.o", "crtbeginS.o", "crtendS.o", "libc_nonshared.a", "libgcc.a"):
        if not (S / "lib" / x).exists(): sys.exit(f"missing sysroot/lib/{x}")


def naoqi_headers(out, sdk):
    tar = tarfile.open(sdk)
    def pick(p):
        q = p.split("/", 1)[1] if "/" in p else ""
        if q.startswith("include/"): return q
    print(f"{pathlib.Path(sdk).name}: {extract(tar, out, pick)} header files")
    if not (out / "include/alcommon/almodule.h").exists(): sys.exit("the SDK has no include/alcommon/almodule.h - is it naoqi-sdk-2.1.4.13-linux64?")


def robot_libs(out, src):
    src = pathlib.Path(src); files = {}
    if src.is_dir():
        for f in src.rglob("*"):
            if f.is_file(): files[f.name] = f.read_bytes
    else:
        tar = tarfile.open(src)
        for m in tar.getmembers():
            if m.isfile(): files[pathlib.PurePosixPath(m.name).name] = (lambda m=m: tar.extractfile(m).read())
    missing = []
    for so, (d, name) in ROBOT_LIBS.items():
        if so not in files: missing.append(so); continue
        p = out / d / name; p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(files[so]())
    if missing: sys.exit(f"not found among the robot libraries: {missing}")
    print(f"robot libraries: {len(ROBOT_LIBS)} files")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sdk", required=True, help="naoqi-sdk-2.1.4.13-linux64.tar.gz")
    ap.add_argument("--robot-libs", required=True, help="robot_libs.tar.gz from the robot, or a folder")
    ap.add_argument("--out", default=str(R / "toolchain/nao")); ap.add_argument("--cache", default=str(R / "toolchain/dl"))
    a = ap.parse_args(); out, cache = pathlib.Path(a.out), pathlib.Path(a.cache)
    if out.exists(): sys.exit(f"{out} already exists - remove it first")
    cache.mkdir(parents=True, exist_ok=True)
    try:
        headers_and_startfiles(out, cache); naoqi_headers(out, a.sdk); robot_libs(out, a.robot_libs)
    except BaseException:
        shutil.rmtree(out, ignore_errors=True); raise
    print("toolchain ready:", out, "- now: python robot/build_robot.py models/rlwalk.pt")


if __name__ == "__main__": main()
