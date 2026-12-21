"""ULNA — YOUR kinematics. Fill in fk() and ik(), then run:

    python3 check_my_kinematics.py

Everything the maths needs is below. (ulna_kinematics.py holds a finished solution that
check_my_kinematics.py uses as the answer key — don't open its ik() if you want no spoilers.)

ARM GEOMETRY (mm), arm straight up = all joints 0:

      grip point  ●              z
                  |  L_TOOL      ^
      J4 (wrist)  ●              |
                  |  L_FORE      |
      J3 (elbow)  ●              |
                  |  L_UPPER     |
      J2 (shoulder)●  <- J2_HEIGHT above the table
      J1 (base)   ▇▇▇            +-----> x (forward)

ANGLE CONVENTIONS (degrees):
  J1  base yaw    — about the vertical z axis. 0 = arm faces +x. Positive turns towards +y.
  J2  shoulder    — measured from vertical. Positive leans the upper arm forward (towards +x when J1 = 0).
  J3  elbow       — relative to the upper arm. Positive bends the forearm further forward.
  J4  wrist pitch — relative to the forearm. Positive tilts the tool further forward.
  J5  wrist roll  — twists the tool about its own axis. It doesn't move the grip point.

  "Tool pitch" = the tool's angle from vertical in the arm's plane:
    0 = pointing straight up, 90 = horizontal (pointing away from the base), 180 = pointing straight down.

JOINT LIMITS (deg): see LIMITS. Outside them, parts hit each other or the cables twist.
"""

J2_HEIGHT = 70.0
L_UPPER = 140.0
L_FORE = 120.0
L_TOOL = 97.0

LIMITS = {"J1": (-150, 150), "J2": (-100, 100), "J3": (-85, 85), "J4": (-70, 70), "J5": (-150, 150)}


def fk(q):
    """Forward kinematics.

    q: (J1, J2, J3, J4, J5) in degrees.
    Return the grip point as (x, y, z) in mm, measured from the centre of the base at table level.

    Tip: work in the vertical plane of the arm first (horizontal distance r, height z),
    then turn that plane by J1.
    """
    raise NotImplementedError("write fk()")


def ik(x, y, z, pitch_deg):
    """Inverse kinematics.

    Target grip point (x, y, z) in mm and the tool pitch you want (degrees, see the conventions above).
    Return (J1, J2, J3, J4, J5) in degrees with J5 = 0, or None if no solution respects LIMITS.

    Suggested route (the maths for each step is yours):
      1. Base: which J1 points the arm's plane at the target?
      2. Flatten to 2-D: the target's horizontal distance r and height above the shoulder.
      3. Wrist point: step back from the grip point along the tool direction by L_TOOL.
      4. Shoulder + elbow: a two-link problem from the shoulder to the wrist point. There are usually
         two answers (elbow one way or the other); try both and keep one inside LIMITS.
      5. Wrist: choose J4 so that J2 + J3 + J4 adds up to the tool pitch you asked for.
      6. Check every angle against LIMITS; return None if nothing fits.
    Extra credit: targets behind the base (turn J1 by 180° and lean backwards).
    """
    raise NotImplementedError("write ik()")


def to_steps(q):
    """Degrees -> Feetech servo positions (4096 steps per turn, 2048 = arm straight up). Rewrite it if you like."""
    return [int(round(2048 + a * 4096 / 360)) for a in q]
