"""ULNA Lite kinematics. Millimetres, degrees, +Z up, home straight up.

CAD reference: concept2/source/fusion/lite.py. These nominal limits come from
ulna_kinematics.py and are NOT a collision certificate for the Lite mesh.
"""
from dataclasses import dataclass
import math
import numpy as np

NAMES = ('J1 base yaw', 'J2 shoulder', 'J3 elbow', 'J4 wrist pitch', 'J5 wrist roll')
LIMITS = np.array([[-150., 150.], [-100., 100.], [-85., 85.], [-70., 70.], [-150., 150.]])
SHOULDER, UPPER, FOREARM, TOOL = 70., 140., 120., 97.
ROLL_Z = 396.5


def pose(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (5,) or not np.isfinite(q).all():
        raise ValueError('Expected five finite joint angles in degrees.')
    if np.any(q < LIMITS[:, 0] - 1e-8) or np.any(q > LIMITS[:, 1] + 1e-8):
        raise ValueError('Joint angle outside nominal limits.')
    return np.clip(q, LIMITS[:, 0], LIMITS[:, 1])


def rotation(axis, angle, origin=(0, 0, 0)):
    a = math.radians(angle)
    c, s = math.cos(a), math.sin(a)
    r = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]]) if axis == 'z' else np.array([[c, 0, s], [0, 1., 0], [-s, 0, c]])
    t = np.eye(4)
    t[:3, :3] = r
    p = np.array(origin)
    t[:3, 3] = p - r @ p
    return t


def transforms(q):
    """Six rest-world -> posed-world transforms, one per rigid link L1..L6."""
    q = pose(q)
    out = [np.eye(4)]
    for axis, z, angle in zip(('z', 'y', 'y', 'y', 'z'), (44., SHOULDER, SHOULDER + UPPER, SHOULDER + UPPER + FOREARM, ROLL_Z), q):
        out.append(out[-1] @ rotation(axis, angle, (0, 0, z)))
    return out


def apply(points, transform):
    return np.asarray(points) @ transform[:3, :3].T + transform[:3, 3]


def fk(q):
    """Base, shoulder, elbow, wrist pitch, wrist roll and grip centre."""
    ts = transforms(q)
    return np.array([apply((0, 0, z), ts[i]) for z, i in ((0, 0), (SHOULDER, 1), (210, 2), (330, 3), (ROLL_Z, 4), (427, 5))])


@dataclass
class IKResult:
    solutions: list
    reason: str

    @property
    def best(self):
        return self.solutions[0] if self.solutions else None


def equivalents(angle, lower, upper):
    return [angle + 360 * k for k in range(-2, 3) if lower - 1e-8 <= angle + 360 * k <= upper + 1e-8]


def ik(target, pitch=90., roll=0., seed=None, limits=None):
    """Analytic position + radial tool-pitch IK, both elbow/base branches.

    Pitch is from +Z toward the target's outward radial direction. At x=y=0,
    the seed's yaw defines that direction. Roll is local tool twist. A five-axis
    arm cannot achieve an arbitrary six-dimensional Cartesian pose.
    Solutions are sorted by distance from seed (home if omitted).
    """
    target = np.asarray(target, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all() or not np.isfinite([pitch, roll]).all():
        raise ValueError('Target, pitch and roll must be finite.')
    seed = pose(np.zeros(5) if seed is None else seed)
    limits = LIMITS if limits is None else np.asarray(limits, dtype=float)
    if limits.shape != (5, 2) or not np.isfinite(limits).all() or np.any(limits[:, 0] > limits[:, 1]):
        raise ValueError('Invalid joint limits.')
    if not limits[4, 0] <= roll <= limits[4, 1]:
        return IKResult([], 'Requested roll is outside joint limits.')
    x, y, z = target
    r = math.hypot(x, y)
    yaw = math.degrees(math.atan2(y, x)) if r > 1e-9 else seed[0]
    solutions, geometrically_reachable = [], False
    for base, radius, phi_deg in ((yaw, r, pitch), (yaw + 180, -r, -pitch)):
        for j1 in equivalents(base, *limits[0]):
            phi = math.radians(phi_deg)
            wr, wz = radius - TOOL * math.sin(phi), z - SHOULDER - TOOL * math.cos(phi)
            c = (wr * wr + wz * wz - UPPER**2 - FOREARM**2) / (2 * UPPER * FOREARM)
            if abs(c) > 1 + 1e-10:
                continue
            geometrically_reachable = True
            for elbow in (math.acos(np.clip(c, -1, 1)), -math.acos(np.clip(c, -1, 1))):
                j3 = math.degrees(elbow)
                j2raw = math.degrees(math.atan2(wr, wz) - math.atan2(FOREARM * math.sin(elbow), UPPER + FOREARM * math.cos(elbow)))
                for j2 in equivalents(j2raw, *limits[1]):
                    for j4 in equivalents(phi_deg - j2 - j3, *limits[3]):
                        q = np.array([j1, j2, j3, j4, roll])
                        try:
                            q = pose(q)
                        except ValueError:
                            continue
                        if np.any(q < limits[:, 0]-1e-8) or np.any(q > limits[:, 1]+1e-8):
                            continue
                        if np.linalg.norm(fk(q)[-1] - target) < 1e-5 and not any(np.allclose(q, old, atol=1e-6) for old in solutions):
                            solutions.append(q)
    solutions.sort(key=lambda q: float(np.linalg.norm(q - seed)))
    reason = f'{len(solutions)} solution(s); nearest current pose selected.' if solutions else ('Position/pitch requires angles outside nominal limits.' if geometrically_reachable else 'Target/pitch is beyond the two-link wrist workspace (or base yaw limits).')
    return IKResult(solutions, reason)


def ik_position(target, seed=None, limits=None):
    """Position-only IK: free tool pitch, preserve roll, prefer nearby joints.

    Search the redundant pitch with the analytic solver, then refine near the
    best branch. This is a bounded search, not a completeness certificate.
    Every returned solution still meets the exact requested grip position.
    """
    target = np.asarray(target, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('Head coordinates must be three finite numbers.')
    seed = pose(np.zeros(5) if seed is None else seed)
    if np.linalg.norm(fk(seed)[-1] - target) < 1e-7:
        return IKResult([seed.copy()], 'Head is already at the requested position.')
    if np.linalg.norm(target - [0, 0, SHOULDER]) > UPPER + FOREARM + TOOL + 1e-7:
        return IKResult([], 'Head target is beyond the arm’s maximum reach.')
    best, best_pitch, cost = None, None, float('inf')
    # Express the current tool pitch in the target's radial plane.
    yaw = math.atan2(target[1], target[0]) if math.hypot(*target[:2]) > 1e-9 else math.radians(seed[0])
    preferred = sum(seed[1:4]) * (1 if math.cos(yaw - math.radians(seed[0])) >= 0 else -1)

    def consider(pitch):
        nonlocal best, best_pitch, cost
        result = ik(target, pitch, seed[4], seed, limits)
        if result.best is not None:
            score = float(np.sum((result.best - seed)**2))
            if score < cost:
                best, best_pitch, cost = result.best, pitch, score

    for pitch in [preferred, *range(-255, 256, 5)]:
        consider(pitch)
    if best is not None:
        for spacing, width in ((.5, 5), (.05, .5)):
            centre = best_pitch
            for pitch in np.arange(centre-width, centre+width+spacing/2, spacing):
                consider(float(pitch))
        return IKResult([best], 'Head position solved; tool angle adjusts automatically.')
    return IKResult([], 'No head-position solution found within joint limits. Move the target closer to the current head position.')
