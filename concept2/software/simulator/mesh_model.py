"""Read the supplied binary STL and attach every connected shell to its link.

STL has no joints, units, colours or body names. This manifest was checked
against Lite CAD and the 22 connected-shell bounding boxes, not inferred anew
from a height cut each frame. Refuse a different STL until its rig is checked.
"""
from pathlib import Path
import hashlib
import struct
import numpy as np
from arm_model import apply, transforms

ASSET = Path(__file__).parent / 'assets' / 'ulna_lite.stl'
# (shell name, rigid link index): servo cases remain on the parent, horns move.
MANIFEST = [
    ('base', 0), ('J1 case', 0), ('J1 horn', 1), ('turret', 1), ('J2 case', 1),
    ('upper horn plate', 2), ('upper idle plate', 2), ('J2 horn', 2), ('upper body', 2), ('J3 case', 2),
    ('fore horn plate', 3), ('fore idle plate', 3), ('J3 horn', 3), ('fore body', 3), ('J4 case', 3),
    ('wrist idle plate', 4), ('wrist horn plate', 4), ('J4 horn', 4), ('J5 case', 4), ('wrist body', 4),
    ('J5 horn', 5), ('fixed jaws', 5),
]
EXPECTED_SHA = '4c1867d96bf38cf675d5194e9259d876f431d6b10dc1df4a6317b8b10105c0f1'
COLORS = ['#dadde0', '#e7e9eb', '#e7e9eb', '#e7e9eb', '#e7e9eb', '#f4f4f0']


class MeshModel:
    def __init__(self, path=ASSET):
        raw = Path(path).read_bytes()
        if hashlib.sha256(raw).hexdigest() != EXPECTED_SHA:
            raise ValueError('STL differs from the rigged Lite model; verify units, rest pose and shell manifest first.')
        n = struct.unpack_from('<I', raw, 80)[0]
        if len(raw) != 84 + n * 50:
            raise ValueError('Invalid binary STL size.')
        dt = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        triangles = np.frombuffer(raw, dtype=dt, offset=84)['vertices'].astype(float)
        vertices, inverse = np.unique(np.round(triangles.reshape(-1, 3), 4), axis=0, return_inverse=True)
        parent = np.arange(len(vertices))

        def root(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        faces = inverse.reshape(-1, 3)
        for face in faces:
            r = root(face[0])
            parent[root(face[1])] = r
            parent[root(face[2])] = r
        labels = np.array([root(face[0]) for face in faces])
        shells = [triangles[labels == label] for label in set(labels)]
        shells.sort(key=lambda t: (t[:, :, 2].min(), t[:, :, 1].min()))
        if len(shells) != len(MANIFEST):
            raise ValueError('STL shell count does not match rig.')
        # Same-min-Z plate pairs ordered by Y: assign idle (-Y) before horn (+Y).
        manifest = list(MANIFEST)
        manifest[5], manifest[6] = manifest[6], manifest[5]
        manifest[10], manifest[11] = manifest[11], manifest[10]
        self.parts = [(name, link, mesh) for (name, link), mesh in zip(manifest, shells)]
        self.triangle_count = len(triangles)

    def posed(self, q):
        ts = transforms(q)
        return [(name, link, apply(mesh, ts[link])) for name, link, mesh in self.parts]

    @staticmethod
    def color(name, link):
        if 'case' in name:
            return '#343a40'
        if 'horn' in name and 'plate' not in name:
            return '#99a2ac'
        if 'plate' in name:
            return '#63707b'
        return COLORS[link]
