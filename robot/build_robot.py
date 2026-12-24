"""Builds the RLWalk module for the real NAO V5 (NAOqi 2.1.4, Atom, i686, glibc 2.13, libstdc++ 6.0.14) on Windows.

  python robot/build_robot.py runs/x/model.pt            # -> build/robot/librlwalk.so (network built in)

Compiler: clang/lld from the ziglang package in .venv. Headers and libraries: the robot's own, from the OpenNAO 2.1.4.13 image,
prepared by robot/make_toolchain.py in toolchain/nao (another place: --toolchain DIR or the NAO_TOOLCHAIN variable).
At the end every undefined symbol of the .so is checked against the robot's libraries (with symbol versions).
"""
import argparse, os, pathlib, shutil, subprocess, sys

R = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(R))


def check(so, dirs):
    """Every undefined, non-weak symbol of the .so must be defined in the robot's libraries (directories of the toolchain)."""
    from elftools.elf.elffile import ELFFile
    from elftools.common.exceptions import ELFError
    def syms(p):
        with open(p, "rb") as f:
            try: e = ELFFile(f)
            except ELFError: return None, set(), {}, set(), set()
            d = e.get_section_by_name(".dynsym"); U, D = {}, set()
            for s in (d.iter_symbols() if d else []):
                if not s.name: continue
                if s["st_shndx"] == "SHN_UNDEF": U[s.name] = s["st_info"]["bind"]
                else: D.add(s.name)
            vd, vr = e.get_section_by_name(".gnu.version_d"), e.get_section_by_name(".gnu.version_r")
            V = set(a.name for _, aux in (vd.iter_versions() if vd else []) for a in aux)
            N = set(a.name for _, aux in (vr.iter_versions() if vr else []) for a in aux)
            return e["e_machine"], D, U, V, N
    m, _, U, _, need = syms(so); have, vers = set(), set()
    for d in dirs:
        for f in pathlib.Path(d).glob("*.so*"):
            r = syms(f)
            if r[0]: have |= r[1]; vers |= r[3]
    miss = sorted(k for k, b in U.items() if k not in have and b != "STB_WEAK"); mv = sorted(need - vers)
    print(f"{m}, {len(U)} undefined symbols, missing in the robot libraries: {len(miss)} {miss[:20]}; symbol versions needed {sorted(need)}, missing {mv}")
    if m != "EM_386" or miss or mv: sys.exit("CHECK FAILED")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("model"); ap.add_argument("--toolchain", default=os.environ.get("NAO_TOOLCHAIN", str(R / "toolchain/nao")))
    a = ap.parse_args(); T = pathlib.Path(a.toolchain); S = T / "sysroot"; out = R / "build/robot"; obj = out / "obj"; obj.mkdir(parents=True, exist_ok=True)
    if not (S / "lib/crti.o").exists(): sys.exit(f"no robot toolchain in {T}")
    from nao.export import export
    src = export(a.model, "robot").parent                                    # build/robot/policy_weights.h
    import ziglang
    zig = str(pathlib.Path(ziglang.__file__).parent / "zig.exe"); zinc = str(pathlib.Path(ziglang.__file__).parent / "lib/include")
    F = ["--target=i686-linux-gnu", "-march=bonnell", "-mtune=bonnell", "-mfpmath=sse", "-mstackrealign", "-fPIC", "-nostdinc", "-isystem", zinc, "-O3", "-DNDEBUG", f"-ffile-prefix-map={R}=."]      # no local paths inside the binary
    C = F + ["-isystem", str(S / "include"), "-std=gnu99", "-ffast-math", "-fno-finite-math-only", "-I", str(src)]
    X = F + ["-nostdinc++"] + sum([["-isystem", str(S / p)] for p in ("include/c++/4.4", "include/c++/4.4/i486-linux-gnu", "include/c++/4.4/backward", "include")], []) + \
        ["-std=gnu++98", "-fno-sized-deallocation", "-Wno-everything", "-I", str(T / "include"), "-I", str(src)]
    objs = []
    for f in ("main.cpp", "rlwalk.cpp", "core.cpp", "remote.cpp"):
        o = obj / (f + ".o"); subprocess.check_call([zig, "clang", "--driver-mode=g++", *X, "-c", str(R / "rlwalk" / f), "-o", str(o)]); objs.append(str(o))
    o = obj / "nao_policy.o"; subprocess.check_call([zig, "clang", *C, "-c", str(R / "robot/nao_policy.c"), "-o", str(o)]); objs.append(str(o))
    libs = [str(T / "lib" / f"lib{n}.so") for n in ("almemoryfastaccess", "alproxies", "alcommon", "boost_signals", "rttools", "alvalue", "alerror", "qimessaging", "qitype",
                                                    "qi", "boost_chrono", "boost_filesystem", "boost_program_options", "boost_regex")] + \
           [str(S / "lib/libdl.so"), str(S / "lib/librt.so")] + [str(T / "lib" / f"lib{n}.so") for n in ("boost_date_time", "boost_system", "boost_locale", "boost_thread")] + [str(S / "lib/libpthread.so")]
    so = out / "librlwalk.so"
    subprocess.check_call([zig, "ld.lld", "-m", "elf_i386", "--eh-frame-hdr", "--hash-style=both", "-z", "noexecstack", f"-L{T / 'lib'}", f"-L{S / 'lib'}",
                           "-shared", "-soname", "librlwalk.so", "-o", str(so), str(S / "lib/crti.o"), str(S / "lib/crtbeginS.o"), *objs, *libs,
                           "-lstdc++", "-lm", "-lgcc_s", "-lpthread", "-lc", str(S / "lib/libc_nonshared.a"), str(S / "lib/crtendS.o"), str(S / "lib/crtn.o")])
    print("built:", so, so.stat().st_size // 1024, "KiB"); check(so, [T / "lib", S / "lib"])
    (out / "source.txt").write_text(a.model)


if __name__ == "__main__": main()
