"""Merge each part's bodies into one single-colour STL, and keep accents as separate STLs,
rotated into print orientation with the lowest point on z = 0."""
import sys, os, glob, numpy as np
RAW, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT + "/single_colour", exist_ok=True); os.makedirs(OUT + "/multi_colour", exist_ok=True)
def load(f):
    d = open(f, 'rb').read(); n = int.from_bytes(d[80:84], 'little')
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(np.float64)
def save(f, tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); l = np.linalg.norm(n, axis=1, keepdims=True); l[l == 0] = 1; n /= l
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    rec['n'] = n; rec['v'] = tris.reshape(-1, 9)
    with open(f, 'wb') as fh:
        fh.write(b'ULNA concept 2 rev B - print orientation'.ljust(80, b' ')); fh.write(np.uint32(len(tris)).tobytes()); fh.write(rec.tobytes())
def rx(deg):
    t = np.radians(deg); c, s = np.cos(t), np.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
ROT = {"P1": np.eye(3), "P2": rx(90), "P3": rx(90), "P4": rx(90), "P5": rx(180), "P6": np.eye(3)}
NAME = {"P1": "P1_base", "P2": "P2_shoulder_turret", "P3": "P3_upper_arm", "P4": "P4_forearm", "P5": "P5_wrist_cartridge", "P6": "P6_end_effector"}
for p, R in ROT.items():
    files = sorted(glob.glob(f"{RAW}/{p}__*.stl"))
    parts = {f: load(f) @ R.T for f in files}
    allv = np.concatenate([t.reshape(-1, 3) for t in parts.values()])
    mn, mx = allv.min(0), allv.max(0); off = np.array([-(mn[0] + mx[0]) / 2, -(mn[1] + mx[1]) / 2, -mn[2]])
    save(f"{OUT}/single_colour/{NAME[p]}.stl", np.concatenate([t + off for t in parts.values()]))
    for f, t in parts.items():
        tag = os.path.basename(f).split("__")[1].replace(".stl", "")
        save(f"{OUT}/multi_colour/{NAME[p]}__{tag}.stl", t + off)
    size = mx - mn
    print(f"{NAME[p]:22s} {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:6.1f} mm  bodies={len(files)}")
