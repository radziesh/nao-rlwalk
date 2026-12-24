"""Official NAO V50 meshes from the local Choregraphe installation (Ogre .mesh v1.41) -> STL for MuJoCo.

  python -m nao.meshes [path to share/alrobotmodel/meshes/nao/V50]

The meshes belong to Aldebaran/SoftBank: the conversion stays local in assets/ (do not distribute).
"""
import pathlib, struct, sys
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = pathlib.Path(r"C:/Program Files (x86)/Aldebaran Robotics/Choregraphe Suite 2.1/share/alrobotmodel/meshes/nao/V50")
OUT = ROOT / "assets"


def read_ogre(path):
    """-> (V, F) of all submeshes."""
    b = path.read_bytes(); p = b.index(b"\n") + 1; V, F, base = [], [], 0; shared = None
    u16 = lambda o: struct.unpack_from("<H", b, o)[0]; u32 = lambda o: struct.unpack_from("<I", b, o)[0]

    def geometry(q):
        """Header lengths are sometimes too small, so the end is computed from the actual data."""
        n = u32(q + 6); q += 10; el, bufs = [], {}
        while q < len(b) and u16(q) in (0x5100, 0x5200):
            if u16(q) == 0x5100:
                q += 6
                while u16(q) == 0x5110:
                    el.append(struct.unpack_from("<5H", b, q + 6)); q += 16
            else:
                st = u16(q + 8); assert u16(q + 10) == 0x5210
                bufs[u16(q + 6)] = (st, q + 16); q += 16 + n * st
        src, typ, _, off, _ = next(e for e in el if e[2] == 1)          # semantic 1 = position
        assert typ == 2                                                  # float3
        st, at = bufs[src]
        raw = np.frombuffer(b, np.uint8, n * st, at).reshape(n, st)[:, off:off + 12]
        return np.frombuffer(raw.tobytes(), "<f4").reshape(n, 3), q

    assert u16(p) == 0x3000, path
    p += 7
    while p + 6 <= len(b):
        i, L = u16(p), u32(p + 2)
        if i == 0x5000:
            shared, p = geometry(p); V.append(shared); sb = base; base += len(shared)
        elif i == 0x4000:
            q = b.index(b"\n", p + 6) + 1; use = b[q]; n = u32(q + 1); wide = b[q + 5]; q += 6
            idx = np.frombuffer(b, "<u4" if wide else "<u2", n, q).astype(np.int64); q += n * (4 if wide else 2)
            if use: F.append(idx.reshape(-1, 3) + sb)
            else:
                v, q = geometry(q); V.append(v); F.append(idx.reshape(-1, 3) + base); base += len(v)
            p = q
        elif i in (0x4010, 0x4100, 0x4200): p += L
        else: break                                                      # bounds, names, edges - not needed
    return np.concatenate(V), np.concatenate(F)


def write_stl(path, V, F):
    t = V[F].astype("<f4"); nr = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); a = np.linalg.norm(nr, axis=1)
    k = a > 1e-14; t, nr = t[k], nr[k] / a[k, None]
    r = np.zeros(len(t), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])); r["n"], r["v"] = nr, t
    path.write_bytes(b"\0" * 80 + struct.pack("<I", len(t)) + r.tobytes()); return len(t)


if __name__ == "__main__":
    src = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else SRC
    OUT.mkdir(exist_ok=True)
    for f in sorted(src.glob("*.mesh")):
        if "Laser" in f.name: continue
        V, F = read_ogre(f)
        n = write_stl(OUT / (f.stem + ".stl"), V, F)
        print(f"{f.stem:20s} V {len(V):6d} F {n:6d}  min {V.min(0).round(4)} max {V.max(0).round(4)}")
