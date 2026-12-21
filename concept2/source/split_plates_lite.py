"""Pack the Lite STLs into 2 multi-part STLs (one per printer), time-balanced, each fitting a 180 x 180 mm bed.
usage: split_plates_lite.py <lite_dir>"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from printprep_lite import load, save
D = sys.argv[1]
def rz(t): return t @ np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]).T      # 90 deg about Z
# (part, rotate 90, x, y of the part's min corner) -- gaps >= 6 mm
PLATES = {
    "ULNA_Lite_printer1_base_upperarm": [
        ("L1_base", 0, 0, 0), ("L3_body", 0, 100, 0),
        ("L3_plate_horn_side", 1, 0, 100), ("L3_plate_idle_side", 1, 0, 130)],
    "ULNA_Lite_printer2_turret_forearm": [           # 4-servo build: no L5 wrist (J5 servo) and no L6 gripper
        ("L4_plate_horn_side", 1, 0, 0), ("L4_plate_idle_side", 1, 0, 29), ("L4_body", 0, 0, 58),
        ("L2_turret", 0, 86, 58)]}
for name, items in PLATES.items():
    tris, boxes = [], []
    for part, rot, x, y in items:
        t = load(os.path.join(D, part + ".stl"))
        if rot: t = rz(t)
        mn = t.reshape(-1, 3).min(0); t = t + np.array([x - mn[0], y - mn[1], -mn[2]])
        v = t.reshape(-1, 3); boxes.append((part, v.min(0)[:2], v.max(0)[:2])); tris.append(t)
    for i in range(len(boxes)):                      # no overlapping footprints
        for j in range(i + 1, len(boxes)):
            a, b = boxes[i], boxes[j]
            assert (a[2] < b[1] - 3).any() or (b[2] < a[1] - 3).any(), (a[0], b[0])
    allv = np.concatenate(tris).reshape(-1, 3); size = allv.max(0) - allv.min(0)
    save(os.path.join(D, name + ".stl"), np.concatenate(tris))
    print(f"{name}: {len(items)} parts, footprint {size[0]:.0f} x {size[1]:.0f} mm, height {size[2]:.0f} mm")
