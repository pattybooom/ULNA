"""Rotate the Lite STLs (exported in zero-pose arm coordinates) into print orientation, lowest point on z = 0.
usage: printprep_lite.py <raw_dir> <out_dir>"""
import sys, os, glob, numpy as np
DT = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
def load(f):
    d = open(f, 'rb').read(); n = int.from_bytes(d[80:84], 'little')
    return np.frombuffer(d[84:84 + n * 50], dtype=DT)['v'].reshape(-1, 3, 3).astype(np.float64)
def save(f, t):
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); l = np.linalg.norm(n, axis=1, keepdims=True); l[l == 0] = 1
    r = np.zeros(len(t), dtype=DT); r['n'] = n / l; r['v'] = t.reshape(-1, 9)
    with open(f, 'wb') as h:
        h.write(b'ULNA concept 2 LITE - print orientation'.ljust(80)); h.write(np.uint32(len(t)).tobytes()); h.write(r.tobytes())
def rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def ry(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
ROT = {"L1_base": np.eye(3), "L2_turret": np.eye(3), "L5_wrist_body": np.eye(3), "L6_end_effector": np.eye(3),
       "L3_body": ry(-90), "L4_body": ry(-90)}                 # bodies lie on their back, channel open upwards
if __name__ == "__main__":
    RAW, OUT = sys.argv[1], sys.argv[2]; os.makedirs(OUT, exist_ok=True)
    for f in sorted(glob.glob(RAW + "/*.stl")):
        k = os.path.basename(f)[:-4]
        R = ROT.get(k, rx(90) if "horn" in k else rx(-90))         # plates: inner (servo-side) face down
        t = load(f) @ R.T; v = t.reshape(-1, 3); mn, mx = v.min(0), v.max(0)
        t = t + np.array([-(mn[0] + mx[0]) / 2, -(mn[1] + mx[1]) / 2, -mn[2]])
        save(os.path.join(OUT, k + ".stl"), t); s = mx - mn
        print(f"{k:22s} {s[0]:6.1f} x {s[1]:6.1f} x {s[2]:5.1f} mm")
