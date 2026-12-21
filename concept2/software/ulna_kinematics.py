"""ULNA concept 2 rev B — kinematic simulator (no hardware needed).

Forward / inverse kinematics for the 5-axis arm, joint-limit checks, a workspace
map and an animated pick-and-place move. Uses only numpy + matplotlib.

    python3 ulna_kinematics.py            # writes workspace.png, path.png, pick_place.gif
    python3 ulna_kinematics.py --show     # also opens an interactive 3-D window

Angles are in degrees. Zero pose = arm straight up (all servos at 2048).
Sign convention here: positive J2/J3/J4 = lean FORWARD (+X). In the Fusion model
the joint axes point the other way, so Fusion shows these angles negated.
"""
import argparse
import math

import numpy as np

# geometry (mm) — matches the drawings / Fusion model
J2_HEIGHT = 70.0      # base bottom to shoulder axis
L_UPPER = 140.0       # J2 -> J3
L_FORE = 120.0        # J3 -> J4
L_TOOL = 97.0         # J4 -> grip point between the jaws (jaw tip is 107)

# clash-free joint limits from the Fusion model (deg). J1/J5 are limited by cables.
LIMITS = {"J1": (-150, 150), "J2": (-100, 100), "J3": (-85, 85), "J4": (-70, 70), "J5": (-150, 150)}


def fk(q):
    """q = (J1..J5) in deg -> list of 3-D points: base, shoulder, elbow, wrist, grip."""
    j1, j2, j3, j4, _ = [math.radians(a) for a in q]
    pts, r, z = [], 0.0, J2_HEIGHT
    plane = [(0.0, 0.0), (r, z)]
    a = j2
    for L, inc in ((L_UPPER, 0.0), (L_FORE, j3), (L_TOOL, j4)):
        a += inc
        r += L * math.sin(a)
        z += L * math.cos(a)
        plane.append((r, z))
    for r, z in plane:
        pts.append((r * math.cos(j1), r * math.sin(j1), z))
    return np.array(pts)


def ik(x, y, z, pitch_deg=90.0):
    """Grip point (mm) + tool pitch from vertical (90 = horizontal, 180 = pointing down).
    Tries both elbow solutions; returns (J1..J5) in deg, or None if unreachable / outside limits."""
    j1 = math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    # the same point can also be reached by turning the base 180 deg and leaning backwards
    flipped = j1 - 180 if j1 > 0 else j1 + 180
    for base, rp, pitch in ((j1, r, pitch_deg), (flipped, -r, -pitch_deg)):
        phi = math.radians(pitch)
        wr, wz = rp - L_TOOL * math.sin(phi), z - J2_HEIGHT - L_TOOL * math.cos(phi)
        c3 = (wr * wr + wz * wz - L_UPPER ** 2 - L_FORE ** 2) / (2 * L_UPPER * L_FORE)
        if abs(c3) > 1:
            continue
        for sign in (1, -1):
            t3 = math.acos(c3) * sign
            # angle of the upper arm measured from vertical
            t2 = math.atan2(wr, wz) - math.atan2(L_FORE * math.sin(t3), L_UPPER + L_FORE * math.cos(t3))
            j2, j3 = math.degrees(t2), math.degrees(t3)
            q = (base, j2, j3, pitch - j2 - j3, 0.0)
            if within_limits(q):
                return q
    return None


def within_limits(q):
    return all(lo <= a <= hi for a, (lo, hi) in zip(q, LIMITS.values()))


def to_steps(q):
    """deg -> Feetech position steps (4096 per turn, 2048 = zero pose)."""
    return [int(round(2048 + a * 4096 / 360)) for a in q]


def workspace(ax):
    rs, zs = [], []
    for j2 in range(-100, 101, 4):
        for j3 in range(-85, 86, 4):
            for j4 in (-70, 0, 70):
                p = fk((0, j2, j3, j4, 0))[-1]
                if p[2] > 0:
                    rs.append(p[0]); zs.append(p[2])
    ax.scatter(rs, zs, s=2, c="#d3222a", alpha=0.25, lw=0)
    ax.axhline(0, color="#333", lw=1)
    ax.add_patch(__import__("matplotlib.patches", fromlist=["Rectangle"]).Rectangle((-65, 0), 130, 41, color="#999"))
    p = fk((0, 0, 0, 0, 0))
    ax.plot(p[:, 0], p[:, 2], "-o", color="#1b1b1b", lw=3)
    ax.set_aspect("equal"); ax.set_xlabel("reach from base axis (mm)"); ax.set_ylabel("height (mm)")
    ax.set_title("Grip-point workspace (side view, joint limits applied)")


def lerp_path(waypoints, steps=30):
    out = []
    for a, b in zip(waypoints, waypoints[1:]):
        for i in range(steps):
            t = (1 - math.cos(math.pi * i / steps)) / 2  # ease in/out, like the servo's acceleration
            out.append(tuple(a[k] + (b[k] - a[k]) * t for k in range(5)))
    out.append(waypoints[-1])
    return out


def main():
    import matplotlib
    ap = argparse.ArgumentParser()
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import animation

    # self-test: FK(IK(p)) == p
    rng = np.random.default_rng(1)
    for _ in range(200):
        q0 = [rng.uniform(lo, hi) for lo, hi in LIMITS.values()]
        q0[4] = 0
        p0 = fk(q0)[-1]
        pitch = q0[1] + q0[2] + q0[3]
        if p0[0] * math.cos(math.radians(q0[0])) + p0[1] * math.sin(math.radians(q0[0])) < 0:
            pitch = -pitch  # point is behind the base: express pitch in the target's own plane
        q = ik(*p0, pitch_deg=pitch)
        assert q is not None and np.allclose(fk(q)[-1], p0, atol=1e-6), (q0, q)
    print("IK/FK self-test passed (200 random poses)")

    fig, ax = plt.subplots(figsize=(7, 5))
    workspace(ax)
    fig.tight_layout(); fig.savefig("workspace.png", dpi=150)

    # pick-and-place: home -> above A -> down A -> lift -> above B -> down B -> home
    home = (0, 0, 0, 0, 0)
    A = [(180, -125, z, 160) for z in (110, 55)]
    B = [(150, 160, z, 160) for z in (110, 55)]
    wps = [home]
    for x, y, z, _ in [A[0], A[1], A[0], B[0], B[1], B[0]]:
        # steepest (most downward-pointing) tool angle the joint limits allow at this point
        q = next((ik(x, y, z, pt) for pt in range(175, 89, -5) if ik(x, y, z, pt)), None)
        assert q is not None, (x, y, z)
        wps.append(q)
    wps.append(home)
    path = lerp_path(wps)
    print("waypoints (deg):")
    for q in wps:
        print("  ", [round(a, 1) for a in q], "-> steps", to_steps(q))

    fig2 = plt.figure(figsize=(6, 6))
    ax3 = fig2.add_subplot(projection="3d")
    tips = np.array([fk(q)[-1] for q in path])

    def draw(i):
        ax3.cla()
        p = fk(path[i])
        ax3.plot(p[:, 0], p[:, 1], p[:, 2], "-o", color="#1b1b1b", lw=4, ms=7, mfc="#d3222a")
        ax3.plot(tips[:i + 1, 0], tips[:i + 1, 1], tips[:i + 1, 2], color="#d3222a", lw=1.5)
        th = np.linspace(0, 2 * np.pi, 40)
        ax3.plot(65 * np.cos(th), 65 * np.sin(th), 0 * th, color="#555")
        ax3.set_xlim(-250, 350); ax3.set_ylim(-300, 300); ax3.set_zlim(0, 450)
        ax3.set_box_aspect((600, 600, 450))
        ax3.set_title(f"ULNA pick & place — frame {i + 1}/{len(path)}")
        return []

    anim = animation.FuncAnimation(fig2, draw, frames=len(path), interval=40)
    anim.save("pick_place.gif", writer=animation.PillowWriter(fps=25))
    draw(len(path) // 3); fig2.savefig("path.png", dpi=150)
    print("wrote workspace.png, path.png, pick_place.gif")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
