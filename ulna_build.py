# ULNA 4-axis arm - Fusion API builder.
# Units: mm (converted to cm for the API). Z up, arm works in the X-Z plane,
# joint axes A1..A3 run along Y. Geometry is modelled in the straight-up "zero" pose.
import adsk.core, adsk.fusion, math

app = adsk.core.Application.get()
design = adsk.fusion.Design.cast(app.activeProduct)
root = design.rootComponent
MM = 0.1

# ---------------- key dimensions (mm) ----------------
BASE_HALF = 80.0          # 160 x 160 footprint
BASE_H = 55.0
BASE_CH = 22.0            # vertical corner chamfer leg
WALL = 3.0
BASE_WALL = 4.0           # thicker so the top bevel and corner-cap recesses leave >= 2.5 mm
TOP_CH = 4.0              # bevel round the top edge of the base
REVEAL = 1.5              # shadow-line inset round the bottom of the base
CAP_RECESS, CAP_T = 1.5, 3.0   # corner caps sit 1.5 mm into the base, 1.5 mm proud
TOP_T = 4.0
FLOOR_T = 4.0
TT_R = 47.5               # turntable 95 dia
TT_Z0, TT_Z1 = 56.0, 64.0
S_Z = TT_Z1 + 46.0        # 110 mm from table; leaves 10 mm under the servo pocket
L_UP = 62.0               # shoulder to elbow
L_FA = 82.0               # elbow to wrist; connector ends face a shared side opening
E_Z = S_Z + L_UP
W_Z = E_Z + L_FA

# Waveshare ST3215 / Feetech STS3215, from Waveshare's 2D drawing (ST3215-2D.zip, 2022-06-08)
# Servo local frame: shaft = +Z at origin, case face z=0, body runs +X.
SV_L, SV_T, SV_H = 45.22, 24.72, 35.0
SV_SHAFT = 10.11          # shaft centre from the near end of the case
HORN_D = 19.2             # aluminium horn
HORN_PROUD = (37.25 - SV_H) / 2   # horn face stands 1.125 mm off the case face
HORN_PCD = 14.0           # 4 holes, 2.5 mm = M3 tapped, on the case axes (not at 45 deg)
HORN_HOLE_ANG = 0.0
CLR = 1.0                 # pocket clearance per side (47 x 26 x 37 pocket)

# Joint housings / yokes (Y)
HR = 21.0                 # housing end radius = half thickness of servo housings
HY0, HY1 = -18.5, 21.5    # housing body y-range, open on -Y for servo insertion
COV0 = -21.5              # cover plate -21.5 .. -18.5
SV_FACE = 18.0            # servo shaft face (y) in arm joints
P_IN, P_OUT = 22.0, 28.0  # yoke plates sit at |y| 22..28 -> arm width 56
PLATE_R = 25.0
# Printer fit settings - tune these to your printer and rebuild.
TOL = 0.15                # per-side clearance for push-in / glued-in parts (inlays, caps, plates)
RUN = 0.2                 # per-side clearance for rotating fits (idler pins)
PIN_R = 4.0               # 8 mm idler pin on covers
PIN_HOLE_R = PIN_R + RUN  # 8.4 mm (or press a 688 bearing into the plate instead)
# Fasteners: every joint uses M3 x 10 socket head cap screws.
M3_CLR, M3_TAP, M3_INS = 1.7, 1.25, 2.0   # radii: clearance, tap straight into the print, heat-set insert
THREADS = 'tap'           # 'tap' = screws cut their own thread in 2.5 mm holes; 'insert' = 4 mm holes for M3 heat-set inserts
M3_HOLE = M3_TAP if THREADS == 'tap' else M3_INS
M3_CB_R, M3_CB_D = 3.25, 2.0   # 6.5 mm counterbore so a x10 screw reaches through 6 mm plates

# ---------------- helpers ----------------
def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)

def V(mm):
    return adsk.core.ValueInput.createByReal(mm * MM)

AXI = {'X': 0, 'Y': 1, 'Z': 2}

def _w(plane, a, b):
    if plane == 'Z':
        return (a, b, 0.0)
    if plane == 'Y':
        return (a, 0.0, b)
    return (0.0, a, b)


class Sk:
    """Sketch on a base plane; (a, b) are world coords: Z->(x,y), Y->(x,z), X->(y,z)."""

    def __init__(self, comp, plane, name=None):
        self.comp, self.plane = comp, plane
        cp = {'X': comp.yZConstructionPlane, 'Y': comp.xZConstructionPlane,
              'Z': comp.xYConstructionPlane}[plane]
        self.sk = comp.sketches.add(cp)
        if name:
            self.sk.name = name
        self.sk.isComputeDeferred = True
        self.lines = self.sk.sketchCurves.sketchLines
        self.arcs = self.sk.sketchCurves.sketchArcs
        self.circles = self.sk.sketchCurves.sketchCircles

    def p(self, a, b):
        return self.sk.modelToSketchSpace(P(*_w(self.plane, a, b)))

    def loop(self, segs):
        """segs[0] = (a, b) start; then ('L', a, b) or ('A', ma, mb, a, b). Must close on start."""
        prev, first_sp, n = self.p(*segs[0]), None, len(segs)
        for i, s in enumerate(segs[1:], 1):
            end_ab = s[1:3] if s[0] == 'L' else s[3:5]
            end3 = self.p(*end_ab)
            end = first_sp if (i == n - 1 and first_sp is not None) else end3
            if s[0] == 'L':
                c = self.lines.addByTwoPoints(prev, end)
            else:
                c = self.arcs.addByThreePoints(prev, self.p(s[1], s[2]), end)
            a_, b_ = c.startSketchPoint, c.endSketchPoint
            if b_.geometry.distanceTo(end3) <= a_.geometry.distanceTo(end3):
                st, nx = a_, b_
            else:
                st, nx = b_, a_
            if first_sp is None:
                first_sp = st
            prev = nx
        return self

    def poly(self, pts):
        return self.loop([pts[0]] + [('L', a, b) for a, b in pts[1:]] + [('L',) + tuple(pts[0])])

    def rect(self, a0, b0, a1, b1):
        return self.poly([(a0, b0), (a1, b0), (a1, b1), (a0, b1)])

    def rrect(self, a0, b0, a1, b1, r):
        k = r * (1 - math.sqrt(0.5))
        return self.loop([(a0 + r, b0),
                          ('L', a1 - r, b0), ('A', a1 - k, b0 + k, a1, b0 + r),
                          ('L', a1, b1 - r), ('A', a1 - k, b1 - k, a1 - r, b1),
                          ('L', a0 + r, b1), ('A', a0 + k, b1 - k, a0, b1 - r),
                          ('L', a0, b0 + r), ('A', a0 + k, b0 + k, a0 + r, b0)])

    def stadium(self, a, b1, b2, r):
        """Obround with semicircle centres (a,b1) and (a,b2), b2 > b1."""
        return self.loop([(a - r, b1), ('L', a - r, b2), ('A', a, b2 + r, a + r, b2),
                          ('L', a + r, b1), ('A', a, b1 - r, a - r, b1)])

    def dshape(self, a, bc, r, bfar):
        """Rectangle of width 2r from bc to bfar, round (semicircle) end centred at (a, bc)."""
        s = -1 if bfar > bc else 1      # semicircle bulges away from bfar
        return self.loop([(a - r, bc), ('L', a - r, bfar), ('L', a + r, bfar), ('L', a + r, bc),
                          ('A', a, bc + s * r, a - r, bc)])

    def hstadium(self, a1, a2, b, r):
        """Obround with semicircle centres (a1,b) and (a2,b), a2 > a1."""
        return self.loop([(a1, b - r), ('L', a2, b - r), ('A', a2 + r, b, a2, b + r),
                          ('L', a1, b + r), ('A', a1 - r, b, a1, b - r)])

    def circle(self, a, b, r):
        self.circles.addByCenterRadius(self.p(a, b), r * MM)
        return self

    def circles_pcd(self, a, b, pcd_r, r, n, start_deg=0.0):
        for i in range(n):
            t = math.radians(start_deg + i * 360.0 / n)
            self.circle(a + pcd_r * math.cos(t), b + pcd_r * math.sin(t), r)
        return self


def extrude(sk, t0, t1, op='new', bodies=None, name=None, pick=None, profs=None):
    """Extrude every profile of sk between world coordinates t0..t1 along the sketch plane normal axis.
    pick='ring' keeps only profiles with an inner loop; profs overrides the profiles (e.g. sketch text)."""
    s = sk.sk
    s.isComputeDeferred = False
    comp = sk.comp
    col = adsk.core.ObjectCollection.create()
    for pr in (profs if profs is not None else s.profiles):
        if pick == 'ring' and pr.profileLoops.count < 2:
            continue
        col.add(pr)
    ops = {'new': adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
           'join': adsk.fusion.FeatureOperations.JoinFeatureOperation,
           'cut': adsk.fusion.FeatureOperations.CutFeatureOperation,
           'intersect': adsk.fusion.FeatureOperations.IntersectFeatureOperation}
    inp = comp.features.extrudeFeatures.createInput(col, ops[op])
    o = s.sketchToModelSpace(adsk.core.Point3D.create(0, 0, 0))
    z = s.sketchToModelSpace(adsk.core.Point3D.create(0, 0, 1))
    nv = [z.x - o.x, z.y - o.y, z.z - o.z][AXI[sk.plane]]
    sgn = 1.0 if nv > 0 else -1.0
    start, dist = sgn * t0, sgn * (t1 - t0)
    if abs(start) > 1e-9:
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(V(start))
    d = (adsk.fusion.ExtentDirections.PositiveExtentDirection if dist > 0
         else adsk.fusion.ExtentDirections.NegativeExtentDirection)
    inp.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(V(abs(dist))), d)
    if bodies is None and op != 'new':
        bodies = list(comp.bRepBodies)      # never let a cut/join reach into other parts
    if bodies is not None:
        inp.participantBodies = bodies
    f = comp.features.extrudeFeatures.add(inp)
    if name:
        f.name = name
        if op == 'new' and f.bodies.count:
            f.bodies.item(0).name = name
    return f


def _mid(e):
    a, b = e.startVertex.geometry, e.endVertex.geometry
    return ((a.x + b.x) / 2 / MM, (a.y + b.y) / 2 / MM, (a.z + b.z) / 2 / MM)


def chamfer_edges(comp, pred, d, name=None):
    """Equal-distance chamfer on every edge of the component's first body where pred(edge) is true."""
    col = adsk.core.ObjectCollection.create()
    for e in comp.bRepBodies.item(0).edges:
        if pred(e):
            col.add(e)
    if col.count == 0:
        raise RuntimeError('chamfer: no edges matched in ' + comp.name)
    inp = comp.features.chamferFeatures.createInput2()
    inp.chamferEdgeSets.addEqualDistanceChamferEdgeSet(col, V(d), False)
    f = comp.features.chamferFeatures.add(inp)
    if name:
        f.name = name
    return f


def front_text(comp, text, x0, z0, x1, z1, height):
    """Sketch text on the XZ plane that reads left-to-right / upright when viewed from -Y (the front)."""
    sk = Sk(comp, 'Y', 'Logo')
    s = sk.sk
    s.isComputeDeferred = False     # text added to a deferred sketch leaves a "reference failure" on extrude
    o = s.sketchToModelSpace(adsk.core.Point3D.create(0, 0, 0))
    ex = s.sketchToModelSpace(adsk.core.Point3D.create(1, 0, 0))
    ey = s.sketchToModelSpace(adsk.core.Point3D.create(0, 1, 0))
    a, b = sk.p(x0, z0), sk.p(x1, z1)
    lo = adsk.core.Point3D.create(min(a.x, b.x), min(a.y, b.y), 0)
    hi = adsk.core.Point3D.create(max(a.x, b.x), max(a.y, b.y), 0)
    ti = s.sketchTexts.createInput2(text, height * MM)
    ti.setAsMultiLine(lo, hi, adsk.core.HorizontalAlignments.CenterHorizontalAlignment,
                      adsk.core.VerticalAlignments.MiddleVerticalAlignment, 0)
    ti.fontName = 'Arial Black'
    ti.textStyle = adsk.fusion.TextStyles.TextStyleBold | adsk.fusion.TextStyles.TextStyleItalic
    ti.isHorizontalFlip = (ex.x - o.x) < 0      # baseline must run +X
    ti.isVerticalFlip = (ey.z - o.z) < 0        # glyph "up" must be +Z
    st = s.sketchTexts.add(ti)
    return sk, st


def relink_text_profile(f):
    """A new-body extrude of sketch text comes in with a 'reference failure' warning; re-pointing the
    profile with the timeline rolled back clears it."""
    sk = f.profile.parentSketch                # read before rolling back
    comp = sk.parentComponent
    f.timelineObject.rollTo(True)
    f.profile = sk.sketchTexts.item(0)
    if f.operation != adsk.fusion.FeatureOperations.NewBodyFeatureOperation:
        # setting the profile resets the participants to every body it touches - e.g. the base housing
        f.participantBodies = list(comp.bRepBodies)
    design.timeline.moveToEnd()


def shrink_sides(comp, d):
    """Offset every side wall (faces not facing +/-Y) of the component's bodies inward by d."""
    faces = []
    for b in comp.bRepBodies:
        for fc in b.faces:
            ok, n = fc.evaluator.getNormalAtPoint(fc.pointOnFace)
            if abs(n.y) < 0.5:
                faces.append(fc)
    inp = comp.features.offsetFacesFeatures.createInput(faces, V(-d))
    comp.features.offsetFacesFeatures.add(inp).name = 'Inlay Clearance'


def fix_logo():
    """Clear the logo text extrude's warning. Has to run as its own step after the build has computed."""
    lg = design.allComponents.itemByName('Base Logo Inlay')
    for f in lg.features.extrudeFeatures:
        if f.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
            relink_text_profile(f)


def identity():
    return adsk.core.Matrix3D.create()


def frame(origin, xa, ya, za):
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(P(*origin), adsk.core.Vector3D.create(*xa),
                              adsk.core.Vector3D.create(*ya), adsk.core.Vector3D.create(*za))
    return m


def rot_z(deg):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(deg), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    return m


def new_comp(parent, name, m=None):
    occ = parent.occurrences.addNewComponent(m or identity())
    occ.component.name = name
    return occ


def find_occ(name, parent=None):
    for o in (parent or root).occurrences:
        if o.component.name == name:
            return o
    raise RuntimeError('occurrence not found: ' + name)


_alib = app.materialLibraries.itemByName('Fusion Appearance Library')
_mlib = app.materialLibraries.itemByName('Fusion Material Library')
FINISH = {'black': 'Plastic - Matte (Black)', 'white': 'Plastic - Matte (White)',
          'servo': 'Plastic - Translucent Matte (Blue)', 'metal': 'Aluminum - Satin'}


def appearance(key):
    n = FINISH[key]
    a = design.appearances.itemByName(n)
    return a if a else design.appearances.addByCopy(_alib.appearances.itemByName(n), n)


def finish(comp, key, abs_plastic=True):
    for b in comp.bRepBodies:
        if abs_plastic:
            b.material = _mlib.materials.itemByName('ABS Plastic')
        b.appearance = appearance(key)


def octagon(half, ch):
    k = half - ch
    return [(-k, -half), (k, -half), (half, -k), (half, k), (k, half), (-k, half), (-half, k), (-half, -k)]


def octagon_inset(half, ch, d):
    # inset an octagon (square half-size `half`, chamfer leg `ch`) by d
    h2 = half - d
    c_line = 2 * half - ch - d * math.sqrt(2)      # x + y = c on the chamfer
    return octagon(h2, 2 * h2 - c_line)


CAP_W = BASE_CH * math.sqrt(2) - 4.0      # 2 mm margin each side of the 31 mm chamfer face
CAP_Z0, CAP_Z1 = FLOOR_T + 5, BASE_H - TOP_CH - 6
LOGO, LOGO_H, LOGO_D = 'ULNA /', 11.0, 1.0
TRIM_ANG = 270            # front-right corner (+X,-Y), to the right of the logo, is a white wrap-around block
TRIM_WRAP = 20.0          # how far the white trim runs onto each neighbouring face


def _rot(pts, ang):
    ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return [(x * ca - y * sa, x * sa + y * ca) for x, y in pts]


def _trim_region(ang):
    """Triangle covering the corner beyond the split line, for the (+,+) corner rotated by ang."""
    k = 2 * BASE_HALF - BASE_CH - TRIM_WRAP        # split line x + y = k
    far = BASE_HALF + 10
    return _rot([(k - far, far), (far, k - far), (far, far)], ang)


def _corner_quad(w, d0, d1, ang):
    """Rectangle lying on the (+,+) corner chamfer face: width w along the face, d0..d1 along its
    outward normal (0 = face), rotated ang degrees about Z to reach the other corners."""
    c = BASE_HALF - BASE_CH / 2
    r = math.sqrt(0.5)
    ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    pts = []
    for s, d in ((-w / 2, d0), (w / 2, d0), (w / 2, d1), (-w / 2, d1)):
        x, y = c - s * r + d * r, c + s * r + d * r
        pts.append((x * ca - y * sa, x * sa + y * ca))
    return pts


# Wiring. STS3215s are daisy-chained on one 3-wire bus: controller -> base -> shoulder -> elbow -> wrist -> head.
# The bus runs inside the base/column/forearm and outside along the -X face of each link (the outside of
# the bend for positive joint angles), held by zip-tie anchors, with a slack loop across each joint.
CABLE_Y = (-16.0, -6.0)   # exit-slot y-range, lined up with the servo connector end
TIE_W, TIE_LEN = 4.0, 12.0
BUS_BORE_R = 6.0          # wrist bridge / tool flange pass-through, fits a 5264 plug (~10 x 5 mm)
BOARD_C = (-45.0, 0.0)    # controller board standoffs in the base (rear half, next to the panel)
BOARD_PITCH = (37.0, 28.0)  # Waveshare Bus Servo Adapter (A) mounting holes
BOARD_SIZE = (42.0, 33.0)
BOARD_T, BOARD_STANDOFF = 1.6, 5.0
BP_BOSS = 4.0             # bottom-plate screw bosses, lets the M3 heads sit flush underneath
# Power and USB come in through one hole in the rear wall and plug straight into the adapter board
# (12 V brick plug into its DC socket, USB-C cable into its USB-C). A zip-tie grip inside takes any tug.
CABLE_HOLE = (24.0, 12.0)   # w x h: a barrel plug (~10 mm) or USB-C plug passes one at a time
CABLE_HOLE_Y, CABLE_HOLE_Z = -35.0, 16.0
CABLE_GRIP = (-67.0, -35.0)  # zip-tie grip on the bottom plate, just inside the hole


def cover_ribs(comp, spans):
    """Two ribs per servo on the cover's inside that close the gap to the servo's back face, so the
    servo is held against the (TOL-clear) front wall instead of sliding along its shaft."""
    s = Sk(comp, 'Y')
    for z0, z1 in spans:
        s.rect(-9, z0, -7, z1).rect(7, z0, 9, z1)
    extrude(s, HY0, SV_FACE - SV_H, 'join', name='Servo Ribs')


def tie_anchor(comp, x_face, yc, z0):
    """Zip-tie bridge on a -X facing surface at x = x_face: two windows joined by a 2 mm deep tunnel."""
    extrude(Sk(comp, 'X').rect(yc - TIE_W / 2, z0, yc + TIE_W / 2, z0 + TIE_LEN), x_face + 2, x_face + 4, 'cut')
    win = Sk(comp, 'X').rect(yc - TIE_W / 2, z0, yc + TIE_W / 2, z0 + 3.5)
    win.rect(yc - TIE_W / 2, z0 + TIE_LEN - 3.5, yc + TIE_W / 2, z0 + TIE_LEN)
    extrude(win, x_face - 0.1, x_face + 4, 'cut', name='Zip-tie Anchor')


def cable_slot(comp, x_face, z0, z1, depth):
    """Slot through a -X facing wall for the bus cable (plug passes through)."""
    extrude(Sk(comp, 'X').rrect(CABLE_Y[0], z0, CABLE_Y[1], z1, 2), x_face - 1, x_face + depth, 'cut',
            name='Cable Slot')


HORN_FACE = SV_FACE + HORN_PROUD          # 19.125: horn face, 2.4 mm inside the housing's horn window


def horn_pad(comp, zs):
    """Boss on a horn-side plate that reaches into the housing's horn window and clamps onto the horn;
    the plate itself stays 0.5 mm clear of the housing so the joint can turn."""
    s = Sk(comp, 'Y')
    for z in zs:
        s.circle(0, z, HORN_D / 2)
    extrude(s, HORN_FACE, P_IN, 'join', name='Horn Pad')


def horn_pattern(sk, a, b):
    sk.circles_pcd(a, b, HORN_PCD / 2, M3_CLR, 4, HORN_HOLE_ANG)
    sk.circle(a, b, 3.5)                    # screwdriver access to the horn's centre screw
    return sk


def counterbores(comp, pts, y_face, inward):
    """6.5 mm counterbores on a Y-facing plate face (inward = +1 if the material is at y > y_face)."""
    s = Sk(comp, 'Y')
    for a, b in pts:
        s.circle(a, b, M3_CB_R)
    extrude(s, y_face - inward * 0.1, y_face + inward * M3_CB_D, 'cut', name='Counterbores')


def horn_pts(a, b):
    return [(a + HORN_PCD / 2 * math.cos(math.radians(HORN_HOLE_ANG + 90 * i)),
             b + HORN_PCD / 2 * math.sin(math.radians(HORN_HOLE_ANG + 90 * i))) for i in range(4)]


# Servo placements: local +X = case body direction, local +Z = shaft
def servo_xf_vertical(z_face):
    return frame((0, 0, z_face), (1, 0, 0), (0, 1, 0), (0, 0, 1))


def servo_xf_joint(axis_z, body_dir):
    # shaft along +Y at the joint axis, case running +Z (body_dir=1) or -Z (body_dir=-1)
    return frame((0, SV_FACE, axis_z), (0, 0, body_dir), (body_dir, 0, 0), (0, 1, 0))


# ---------------- parts ----------------
def build_servo(parent, name='STS3215 Servo'):
    occ = new_comp(parent, name)
    c = occ.component
    lo, hi = -SV_SHAFT, SV_L - SV_SHAFT
    horn_t = (37.25 - 29.0) / 2                    # 4.125 mm horn, sunk into the case face
    extrude(Sk(c, 'Z').rect(lo, -SV_T / 2, hi, SV_T / 2), -SV_H, 0, 'new', name='Servo Case')
    extrude(Sk(c, 'Z').circle(0, 0, HORN_D / 2 + 0.2), HORN_PROUD - horn_t, 0.1, 'cut')
    # cable lead stub at the far end
    extrude(Sk(c, 'Z').rect(hi, -4, hi + 3, 4), -SV_H + 4, -SV_H + 10, 'join')
    horn = extrude(Sk(c, 'Z').circle(0, 0, HORN_D / 2), HORN_PROUD - horn_t, HORN_PROUD, 'new',
                   name='Horn').bodies.item(0)
    hk = Sk(c, 'Z').circles_pcd(0, 0, HORN_PCD / 2, 1.25, 4, HORN_HOLE_ANG).circle(0, 0, 1.3)
    extrude(hk, HORN_PROUD - horn_t - 0.1, HORN_PROUD + 0.1, 'cut', bodies=[horn])
    case = c.bRepBodies.itemByName('Servo Case')
    case.appearance = appearance('servo')
    horn.appearance = appearance('metal')
    return occ


def build_base():
    L0 = new_comp(root, 'L0 Base')
    L = L0.component

    # Base housing (black): shell, open bottom, thrust ring, screw bosses, rear cable port
    h = new_comp(L, 'Base Housing').component
    extrude(Sk(h, 'Z').poly(octagon(BASE_HALF, BASE_CH)), 0, BASE_H, 'new', name='Base Housing')
    chamfer_edges(h, lambda e: abs(e.startVertex.geometry.z / MM - BASE_H) < 0.01
                  and abs(e.endVertex.geometry.z / MM - BASE_H) < 0.01, TOP_CH, 'Top Bevel')
    extrude(Sk(h, 'Z').poly(octagon_inset(BASE_HALF, BASE_CH, BASE_WALL)), 0, BASE_H - TOP_T, 'cut')
    extrude(Sk(h, 'Z').poly(octagon(BASE_HALF + 5, BASE_CH)).poly(octagon_inset(BASE_HALF, BASE_CH, REVEAL)),
            -0.1, FLOOR_T, 'cut', pick='ring', name='Bottom Reveal')
    extrude(Sk(h, 'Z').circle(0, 0, 22), BASE_H - TOP_T - 1, BASE_H + 1, 'cut')
    extrude(Sk(h, 'Z').circle(0, 0, TT_R + 2.5), BASE_H, BASE_H + 0.5, 'join', name='Turntable Plinth')
    extrude(Sk(h, 'Z').circle(0, 0, 43), BASE_H, BASE_H + 0.6, 'cut')
    extrude(Sk(h, 'Z').circle(0, 0, 42), BASE_H, TT_Z0, 'join')            # sliding thrust ring
    extrude(Sk(h, 'Z').circle(0, 0, 38), BASE_H, TT_Z0 + 0.1, 'cut')
    bs = Sk(h, 'Z')
    for sx in (-1, 1):
        for sy in (-1, 1):
            bs.circle(sx * 55, sy * 55, 5)
    extrude(bs, FLOOR_T + BP_BOSS, BASE_H - TOP_T, 'join')                       # meets the bottom plate's bosses
    bh = Sk(h, 'Z')
    for sx in (-1, 1):
        for sy in (-1, 1):
            bh.circle(sx * 55, sy * 55, M3_HOLE)
    extrude(bh, FLOOR_T + BP_BOSS, FLOOR_T + BP_BOSS + 10, 'cut')
    # Rear cable hole (-X face) for the power brick and USB-C cables
    hw, hh = CABLE_HOLE[0] / 2, CABLE_HOLE[1] / 2
    extrude(Sk(h, 'X').rrect(CABLE_HOLE_Y - hw, CABLE_HOLE_Z - hh, CABLE_HOLE_Y + hw, CABLE_HOLE_Z + hh, hh - 0.1),
            -BASE_HALF - 1, -BASE_HALF + BASE_WALL + 1, 'cut', name='Cable Hole')
    rs = Sk(h, 'Z')                                                             # corner-cap recesses
    for ang in (0, 90, 180, 270):
        if ang != TRIM_ANG:
            rs.poly(_corner_quad(CAP_W + 2 * TOL, -CAP_RECESS, 1.0, ang))
    extrude(rs, CAP_Z0 - TOL, CAP_Z1 + TOL, 'cut', name='Corner Cap Recess')
    extrude(Sk(h, 'Z').poly(_trim_region(TRIM_ANG)), FLOOR_T, BASE_H + 1, 'cut', name='Corner Trim Split')
    lsk, lst = front_text(h, LOGO, -48, 14, 20, 34, LOGO_H)                     # logo inlay pocket
    extrude(lsk, -BASE_HALF - 0.1, -BASE_HALF + LOGO_D, 'cut', profs=[lst], name='Logo Recess')
    finish(h, 'black')

    # Corner trim (white, glued): same outer form as the housing, bevel included, above the bottom reveal
    tr = new_comp(L, 'Base Corner Trim').component
    extrude(Sk(tr, 'Z').poly(octagon(BASE_HALF, BASE_CH)), 0, BASE_H, 'new', name='Base Corner Trim')
    chamfer_edges(tr, lambda e: abs(e.startVertex.geometry.z / MM - BASE_H) < 0.01
                  and abs(e.endVertex.geometry.z / MM - BASE_H) < 0.01, TOP_CH, 'Top Bevel')
    extrude(Sk(tr, 'Z').poly(octagon_inset(BASE_HALF, BASE_CH, BASE_WALL)), -0.1, BASE_H - TOP_T, 'cut')
    extrude(Sk(tr, 'Z').poly(_trim_region(TRIM_ANG)), FLOOR_T, BASE_H + 1, 'intersect')
    finish(tr, 'white')

    # Logo inlay (white, glued into the recess)
    lg = new_comp(L, 'Base Logo Inlay').component
    lsk, lst = front_text(lg, LOGO, -48, 14, 20, 34, LOGO_H)
    # (a new-body text extrude comes in with a reference-failure warning; intersecting a blank with it doesn't)
    extrude(Sk(lg, 'Y').rect(-50, 12, 22, 36), -BASE_HALF, -BASE_HALF + LOGO_D, 'new', name='Base Logo Inlay')
    extrude(lsk, -BASE_HALF - 0.1, -BASE_HALF + LOGO_D + 0.1, 'intersect', profs=[lst])
    shrink_sides(lg, TOL)                     # letters TOL smaller all round than their recess
    finish(lg, 'white')

    # Bottom plate (black) with integrated servo cradle - screws up into the bosses
    bp = new_comp(L, 'Base Bottom Plate').component
    extrude(Sk(bp, 'Z').poly(octagon_inset(BASE_HALF, BASE_CH, BASE_WALL + 2 * TOL)), 0, FLOOR_T, 'new', name='Base Bottom Plate')
    lo, hi = -SV_SHAFT, SV_L - SV_SHAFT
    servo_z0 = BASE_H - TOP_T - 2 - SV_H          # servo face sits 2 mm under the top plate
    extrude(Sk(bp, 'Z').rect(lo - CLR - WALL, -SV_T / 2 - 0.64 - WALL, hi + CLR + WALL, SV_T / 2 + 0.64 + WALL),
            FLOOR_T, servo_z0 + 20, 'join')
    extrude(Sk(bp, 'Z').rect(lo - CLR, -SV_T / 2 - 0.64, hi + CLR, SV_T / 2 + 0.64), servo_z0, servo_z0 + 21, 'cut')
    extrude(Sk(bp, 'X').rect(-6, servo_z0 + 2, 6, servo_z0 + 21), hi, hi + CLR + WALL + 1, 'cut')
    corners = [(sx * 55, sy * 55) for sx in (-1, 1) for sy in (-1, 1)]
    pb = Sk(bp, 'Z')
    for x, y in corners:
        pb.circle(x, y, 5)
    extrude(pb, FLOOR_T, FLOOR_T + BP_BOSS, 'join', name='Screw Bosses')       # so the heads can sit flush
    ph, pc = Sk(bp, 'Z'), Sk(bp, 'Z')
    for x, y in corners:
        ph.circle(x, y, M3_CLR)
        pc.circle(x, y, M3_CB_R)
    extrude(ph, -0.1, FLOOR_T + BP_BOSS + 0.1, 'cut')
    extrude(pc, -0.1, 3.2, 'cut', name='Counterbores')                         # M3 SHCS head is 3 mm tall

    # Bus Servo Adapter (A): 42 x 33 board, 2.5 mm holes on 37 x 28. The holes are too small for M3, so
    # the board drops over 2.2 mm pegs and two M3 x 10 screws + washers clamp its edge.
    bx, by = BOARD_PITCH[0] / 2, BOARD_PITCH[1] / 2
    holes = [(BOARD_C[0] + sx * bx, BOARD_C[1] + sy * by) for sx in (-1, 1) for sy in (-1, 1)]
    clamps = [(BOARD_C[0] + bx, BOARD_C[1] + BOARD_SIZE[1] / 2 + 2.0),
              (BOARD_C[0] - bx, BOARD_C[1] - BOARD_SIZE[1] / 2 - 2.0)]
    top = FLOOR_T + BOARD_STANDOFF
    so = Sk(bp, 'Z')
    for x, y in holes:
        so.circle(x, y, 2.75)
    extrude(so, FLOOR_T, top, 'join', name='Board Standoffs')
    cp = Sk(bp, 'Z')
    for x, y in clamps:
        cp.circle(x, y, 3.5)
    extrude(cp, FLOOR_T, top + BOARD_T, 'join', name='Board Clamp Posts')
    extrude(Sk(bp, 'Z').rect(BOARD_C[0] - BOARD_SIZE[0] / 2 - TOL, BOARD_C[1] - BOARD_SIZE[1] / 2 - TOL,
                             BOARD_C[0] + BOARD_SIZE[0] / 2 + TOL, BOARD_C[1] + BOARD_SIZE[1] / 2 + TOL),
            top, top + BOARD_T + 1, 'cut')                                      # keep the posts out of the board
    pg = Sk(bp, 'Z')
    for x, y in holes:
        pg.circle(x, y, 1.1)
    extrude(pg, top, top + BOARD_T + 0.4, 'join', name='Board Pegs')
    ch = Sk(bp, 'Z')
    for x, y in clamps:
        ch.circle(x, y, M3_HOLE)
    extrude(ch, top + BOARD_T - 10, top + BOARD_T + 0.1, 'cut')
    # Cable grip: the cables lie on this block and a zip tie through its tunnel holds them
    gx, gy = CABLE_GRIP
    extrude(Sk(bp, 'Z').rect(gx - 5, gy - 4, gx + 5, gy + 4), FLOOR_T, FLOOR_T + 6, 'join', name='Cable Grip')
    extrude(Sk(bp, 'X').rect(gy - 5, FLOOR_T + 1.5, gy + 5, FLOOR_T + 3.5), gx - 1.5, gx + 1.5, 'cut')
    finish(bp, 'black')

    # Corner caps (white, glued into recesses, 1.5 mm proud) - one component, four occurrences
    cap_occ = new_comp(L, 'Base Corner Cap')
    cap = cap_occ.component
    extrude(Sk(cap, 'Z').poly(_corner_quad(CAP_W, -CAP_RECESS, CAP_T - CAP_RECESS, 0)),
            CAP_Z0, CAP_Z1, 'new', name='Base Corner Cap')
    front_d = (BASE_HALF - BASE_CH / 2) * math.sqrt(2) + CAP_T - CAP_RECESS   # cap front face, along (1,1)/sqrt2
    chamfer_edges(cap, lambda e: abs((_mid(e)[0] + _mid(e)[1]) / math.sqrt(2) - front_d) < 0.01
                  and abs(e.startVertex.geometry.z - e.endVertex.geometry.z) < 1e-4, 1.0, 'Cap Bevel')
    finish(cap, 'white')
    for ang in (90, 180, 270):
        if ang != TRIM_ANG:
            L.occurrences.addExistingComponent(cap, rot_z(ang))

    # Base servo (A0)
    sv = build_servo(L)          # modelled at identity, then re-placed
    L.occurrences.addExistingComponent(sv.component, servo_xf_vertical(servo_z0 + SV_H))
    sv.deleteMe()
    return L0


def build_turret():
    L1 = new_comp(root, 'L1 Turret')
    L = L1.component
    horn_top = BASE_H - TOP_T - 2 + HORN_PROUD              # base servo horn face

    # Turntable (white)
    t = new_comp(L, 'Turntable').component
    extrude(Sk(t, 'Z').circle(0, 0, TT_R), TT_Z0, TT_Z1, 'new', name='Turntable')
    chamfer_edges(t, lambda e: abs(e.startVertex.geometry.z / MM - TT_Z1) < 0.01, 1.5, 'Turntable Bevel')
    extrude(Sk(t, 'Z').circle(0, 0, 11), horn_top, TT_Z0, 'join')              # hub boss onto the horn
    extrude(Sk(t, 'Z').circle(0, 0, 3.5), horn_top - 1, TT_Z1 + 1, 'cut')
    # M3 x 10 down into the horn's tapped holes; fit before the column goes on (it covers them)
    extrude(Sk(t, 'Z').circles_pcd(0, 0, HORN_PCD / 2, M3_CLR, 4, HORN_HOLE_ANG), horn_top - 0.1, TT_Z1 + 0.1, 'cut')
    extrude(Sk(t, 'Z').circles_pcd(0, 0, HORN_PCD / 2, M3_CB_R, 4, HORN_HOLE_ANG), horn_top + 7, TT_Z1 + 0.1, 'cut',
            name='Counterbores')
    extrude(Sk(t, 'Z').hstadium(-4, 4, -16, 3.5), horn_top - 1, TT_Z1 + 1, 'cut')  # bus pass-through (plug fits)
    cs = Sk(t, 'Z')
    for sx in (-1, 1):
        for sy in (-1, 1):
            cs.circle(sx * 18, sy * 18, M3_CLR)
    extrude(cs, TT_Z0 - 1, TT_Z1 + 1, 'cut')
    cb = Sk(t, 'Z')
    for sx in (-1, 1):
        for sy in (-1, 1):
            cb.circle(sx * 18, sy * 18, 3.2)
    extrude(cb, TT_Z0 - 1, TT_Z0 + 3, 'cut')                                     # counterbores from below
    extrude(Sk(t, 'Z').circles_pcd(0, 0, 41, 2, 12, 15), TT_Z1 - 2, TT_Z1 + 1, 'cut')
    finish(t, 'white')

    # Shoulder column (black) with shoulder servo housing, open on -Y
    c = new_comp(L, 'Shoulder Column').component
    col_top = S_Z - 36
    extrude(Sk(c, 'Z').rrect(-27.5, -27.5, 27.5, 27.5, 8), TT_Z1, col_top, 'new', name='Shoulder Column')
    extrude(Sk(c, 'Y').dshape(0, S_Z, HR, col_top - 8), HY0, HY1, 'join')
    extrude(Sk(c, 'Y').rect(-SV_T / 2 - 0.64, S_Z - (SV_L - SV_SHAFT) - CLR, SV_T / 2 + 0.64, S_Z + SV_SHAFT + CLR),
            HY0 - 1, SV_FACE + TOL, 'cut')
    extrude(Sk(c, 'Y').circle(0, S_Z, 12), SV_FACE, HY1 + 1, 'cut')                 # horn window
    extrude(Sk(c, 'Z').circle(0, 0, 3.5), TT_Z1 - 1, S_Z - (SV_L - SV_SHAFT), 'cut')  # tool access to base horn screw
    extrude(Sk(c, 'Z').stadium(0, -16, -10, 5.5), TT_Z1 - 1, S_Z - (SV_L - SV_SHAFT) + 1, 'cut')  # cable
    ins = Sk(c, 'Z')
    for sx in (-1, 1):
        for sy in (-1, 1):
            ins.circle(sx * 18, sy * 18, M3_HOLE)
    extrude(ins, TT_Z1 - 0.1, TT_Z1 + 8, 'cut')
    sc = Sk(c, 'Y')
    for zx in ((-17, col_top + 7), (17, col_top + 7), (-17, S_Z + 3), (17, S_Z + 3)):
        sc.circle(zx[0], zx[1], M3_HOLE)
    extrude(sc, HY0 - 0.1, HY0 + 10, 'cut')
    sv_end = S_Z - (SV_L - SV_SHAFT)                      # connector end of the shoulder servo
    # Give the lead stub a path from the underside of the case to the side port.
    extrude(Sk(c, 'X').rrect(CABLE_Y[0], sv_end - 4.5, CABLE_Y[1], sv_end + 3.5, 1),
            -28.5, 5, 'cut', name='Shoulder Connector Clearance')
    tie_anchor(c, -HR, 0, S_Z - 17)
    finish(c, 'black')

    # Shoulder cover (white) with idler pin
    cv = new_comp(L, 'Shoulder Cover').component
    extrude(Sk(cv, 'Y').dshape(0, S_Z, HR, col_top), COV0, HY0, 'new', name='Shoulder Cover')
    extrude(Sk(cv, 'Y').circle(0, S_Z, PIN_R), -P_OUT, COV0, 'join')
    cover_ribs(cv, ((S_Z - 31, S_Z - 13),))           # clear of the rear horn boss
    sh = Sk(cv, 'Y')
    for zx in ((-17, col_top + 7), (17, col_top + 7), (-17, S_Z + 3), (17, S_Z + 3)):
        sh.circle(zx[0], zx[1], M3_CLR)
    extrude(sh, COV0 - 0.1, HY0 + 0.1, 'cut')
    finish(cv, 'white')

    sv_comp = design.allComponents.itemByName('STS3215 Servo')
    L.occurrences.addExistingComponent(sv_comp, servo_xf_joint(S_Z, -1))
    return L1


def _yoke_plate(comp, y0, y1, horn_side, outline):
    """outline(sk) draws the plate; holes at the joint axes are added by the caller."""
    extrude(outline(Sk(comp, 'Y')), y0, y1, 'new', name=comp.name)


def build_upper_arm():
    L2 = new_comp(root, 'L2 Upper Arm')
    L = L2.component
    core_z0, core_z1 = S_Z + 26, E_Z - 26
    core_mid = (core_z0 + core_z1) / 2
    screws = [(-14, core_mid), (14, core_mid)]

    for nm, y0, y1, horn_side in (('Upper Arm Plate (Horn Side)', P_IN, P_OUT, True),
                                  ('Upper Arm Plate (Idler Side)', -P_OUT, -P_IN, False)):
        pc = new_comp(L, nm).component
        extrude(Sk(pc, 'Y').stadium(0, S_Z, E_Z, PLATE_R), y0, y1, 'new', name=nm)
        if horn_side:
            horn_pad(pc, (S_Z, E_Z))
        hs = Sk(pc, 'Y')
        for z in (S_Z, E_Z):
            if horn_side:
                horn_pattern(hs, 0, z)
            else:
                hs.circle(0, z, PIN_HOLE_R)
        for a, b in screws:
            hs.circle(a, b, M3_CLR)
        extrude(hs, (HORN_FACE if horn_side else y0) - 0.1, y1 + 0.1, 'cut')
        cbs = list(screws) + (horn_pts(0, S_Z) + horn_pts(0, E_Z) if horn_side else [])
        counterbores(pc, cbs, y1 if horn_side else y0, -1 if horn_side else 1)
        finish(pc, 'white')

    cc = new_comp(L, 'Upper Arm Core').component
    extrude(Sk(cc, 'Y').rect(-20, core_z0, 20, core_z1), -P_IN, P_IN, 'new', name='Upper Arm Core')
    for y0, y1 in ((-P_IN - 0.1, -P_IN + 10), (P_IN - 10, P_IN + 0.1)):
        s = Sk(cc, 'Y')
        for a, b in screws:
            s.circle(a, b, M3_HOLE)
        extrude(s, y0, y1, 'cut')
    extrude(Sk(cc, 'Z').circle(0, 0, 4), core_z0 - 1, core_z1 + 1, 'cut')      # spare internal channel
    # Across the short core: two windows joined by a buried zip-tie tunnel.
    extrude(Sk(cc, 'X').rect(-7, core_mid - 2, 7, core_mid + 2), -18, -16, 'cut')
    slots = Sk(cc, 'X').rect(-7, core_mid - 2, -3, core_mid + 2)
    slots.rect(3, core_mid - 2, 7, core_mid + 2)
    extrude(slots, -20.1, -16, 'cut', name='Zip-tie Anchor')
    finish(cc, 'black')
    return L2


def build_forearm():
    L3 = new_comp(root, 'L3 Forearm')
    L = L3.component
    screws = [(-17, E_Z + 21), (17, E_Z + 21), (-17, W_Z - 21), (17, W_Z - 21)]

    b = new_comp(L, 'Forearm Body').component
    extrude(Sk(b, 'Y').stadium(0, E_Z, W_Z, HR), HY0, HY1, 'new', name='Forearm Body')
    tx = SV_T / 2 + 0.64
    extrude(Sk(b, 'Y').rect(-tx, E_Z - SV_SHAFT - CLR, tx, E_Z + SV_L - SV_SHAFT + CLR), HY0 - 1, SV_FACE + TOL, 'cut')
    extrude(Sk(b, 'Y').rect(-tx, W_Z - (SV_L - SV_SHAFT) - CLR, tx, W_Z + SV_SHAFT + CLR), HY0 - 1, SV_FACE + TOL, 'cut')
    extrude(Sk(b, 'Y').circle(0, E_Z, 12).circle(0, W_Z, 12), SV_FACE, HY1 + 1, 'cut')
    extrude(Sk(b, 'Y').rect(-5, E_Z + 30, 5, W_Z - 30), HY0 - 1, 10, 'cut')      # cable channel between pockets
    s = Sk(b, 'Y')
    for a, z in screws:
        s.circle(a, z, M3_HOLE)
    extrude(s, HY0 - 0.1, HY0 + 10, 'cut')
    mid = (E_Z + W_Z) / 2
    cable_slot(b, -HR, mid - 9, mid + 9, HR - 4)          # shared opening at both connector ends
    tie_anchor(b, -HR, 0, E_Z + 12)
    tie_anchor(b, -HR, 0, W_Z - 30)
    finish(b, 'black')

    cv = new_comp(L, 'Forearm Cover').component
    extrude(Sk(cv, 'Y').stadium(0, E_Z, W_Z, HR), COV0, HY0, 'new', name='Forearm Cover')
    extrude(Sk(cv, 'Y').circle(0, E_Z, PIN_R).circle(0, W_Z, PIN_R), -P_OUT, COV0, 'join')
    cover_ribs(cv, ((E_Z + 13, E_Z + 31), (W_Z - 31, W_Z - 13)))   # clear of the rear horn bosses
    s = Sk(cv, 'Y')
    for a, z in screws:
        s.circle(a, z, M3_CLR)
    extrude(s, COV0 - 0.1, HY0 + 0.1, 'cut')
    finish(cv, 'white')

    sv_comp = design.allComponents.itemByName('STS3215 Servo')
    L.occurrences.addExistingComponent(sv_comp, servo_xf_joint(E_Z, 1))     # A2 elbow
    L.occurrences.addExistingComponent(sv_comp, servo_xf_joint(W_Z, -1))    # A3 wrist
    return L3


def build_wrist():
    L4 = new_comp(root, 'L4 Wrist')
    L = L4.component
    br0, br1 = W_Z + 24, W_Z + 38
    fl1 = br1 + 6
    screws = [(-12, W_Z + 31), (12, W_Z + 31)]

    for nm, y0, y1, horn_side in (('Wrist Plate (Horn Side)', P_IN, P_OUT, True),
                                  ('Wrist Plate (Idler Side)', -P_OUT, -P_IN, False)):
        pc = new_comp(L, nm).component
        extrude(Sk(pc, 'Y').dshape(0, W_Z, HR, br1), y0, y1, 'new', name=nm)
        if horn_side:
            horn_pad(pc, (W_Z,))
        hs = Sk(pc, 'Y')
        if horn_side:
            horn_pattern(hs, 0, W_Z)
        else:
            hs.circle(0, W_Z, PIN_HOLE_R)
        for a, z in screws:
            hs.circle(a, z, M3_CLR)
        extrude(hs, (HORN_FACE if horn_side else y0) - 0.1, y1 + 0.1, 'cut')
        cbs = list(screws) + (horn_pts(0, W_Z) if horn_side else [])
        counterbores(pc, cbs, y1 if horn_side else y0, -1 if horn_side else 1)
        finish(pc, 'white')

    bc = new_comp(L, 'Wrist Bridge').component
    extrude(Sk(bc, 'Y').rect(-HR, br0, HR, br1), -P_IN, P_IN, 'new', name='Wrist Bridge')
    for y0, y1 in ((-P_IN - 0.1, -P_IN + 10), (P_IN - 10, P_IN + 0.1)):
        s = Sk(bc, 'Y')
        for a, z in screws:
            s.circle(a, z, M3_HOLE)
        extrude(s, y0, y1, 'cut')
    extrude(Sk(bc, 'Z').circle(0, 0, BUS_BORE_R), br0 - 1, br1 + 1, 'cut')
    extrude(Sk(bc, 'X').rrect(-4.5, br0 + 2, 4.5, br1 - 2, 1.5), -HR - 1, 0, 'cut', name='Cable Slot')
    extrude(Sk(bc, 'Z').circles_pcd(0, 0, 14, M3_HOLE, 4, 0), br1 - 8, br1 + 0.1, 'cut')
    finish(bc, 'black')

    # Tool flange (white): universal head interface
    fc = new_comp(L, 'Tool Flange').component
    extrude(Sk(fc, 'Z').circle(0, 0, 22), br1, fl1, 'new', name='Tool Flange')
    extrude(Sk(fc, 'Z').circle(0, 0, BUS_BORE_R), br1 - 0.1, fl1 + 0.1, 'cut')            # bus pass-through
    extrude(Sk(fc, 'Z').circle(0, 0, 10), fl1 - 2, fl1 + 0.1, 'cut')                      # 20 mm locating socket
    extrude(Sk(fc, 'Z').circles_pcd(0, 0, 16, M3_HOLE, 4, 45), fl1 - 5, fl1 + 0.1, 'cut')  # head mount, M3
    extrude(Sk(fc, 'Z').circles_pcd(0, 0, 14, M3_CLR, 4, 0), br1 - 0.1, fl1 + 0.1, 'cut')  # flange -> bridge
    extrude(Sk(fc, 'Z').circles_pcd(0, 0, 14, 3.1, 4, 0), fl1 - 3, fl1 + 0.1, 'cut')
    dt = math.radians(22.5)
    extrude(Sk(fc, 'Z').circle(19 * math.cos(dt), 19 * math.sin(dt), 1.55), fl1 - 4, fl1 + 0.1, 'cut')  # clocking dowel
    finish(fc, 'white')
    return L4


def _axis_point(comp, xyz):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = 'Joint Axis Ref'
    sp = sk.sketchPoints.add(sk.modelToSketchSpace(P(*xyz)))
    sk.isVisible = False
    return sp


def build_joints():
    L0, L1, L2, L3, L4 = (find_occ(n) for n in ('L0 Base', 'L1 Turret', 'L2 Upper Arm', 'L3 Forearm', 'L4 Wrist'))
    L0.isGrounded = True
    for link in (L0, L1, L2, L3, L4):        # without these only the first child part follows the joint
        col = adsk.core.ObjectCollection.create()
        for c in link.childOccurrences:
            col.add(c)
        root.rigidGroups.add(col, True).name = link.component.name + ' Rigid'
    specs = [('A0 Base', L1, L0, (0, 0, TT_Z0), adsk.fusion.JointDirections.ZAxisJointDirection, -180, 180),
             ('A1 Shoulder', L2, L1, (0, 0, S_Z), adsk.fusion.JointDirections.YAxisJointDirection, -95, 95),
             ('A2 Elbow', L3, L2, (0, 0, E_Z), adsk.fusion.JointDirections.YAxisJointDirection, -95, 95),
             ('A3 Wrist', L4, L3, (0, 0, W_Z), adsk.fusion.JointDirections.YAxisJointDirection, -90, 90)]
    out = []
    for name, moving, parent, xyz, d, lo, hi in specs:
        sp = _axis_point(parent.component, xyz).createForAssemblyContext(parent)
        geo = adsk.fusion.JointGeometry.createByPoint(sp)
        ji = root.asBuiltJoints.createInput(moving, parent, geo)
        ji.setAsRevoluteJointMotion(d)
        j = root.asBuiltJoints.add(ji)
        j.name = name
        lim = j.jointMotion.rotationLimits
        lim.minimumValue = math.radians(lo)
        lim.maximumValue = math.radians(hi)
        lim.isMinimumValueEnabled = True
        lim.isMaximumValueEnabled = True
        out.append(j)
    return out


def pose(a0=0, a1=0, a2=0, a3=0):
    for n, v in (('A0 Base', a0), ('A1 Shoulder', a1), ('A2 Elbow', a2), ('A3 Wrist', a3)):
        root.asBuiltJoints.itemByName(n).jointMotion.rotationValue = math.radians(v)
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()               # capture position so a recompute doesn't snap back


def build_all(joints=True):
    design.designIntent = adsk.fusion.DesignIntentTypes.HybridDesignIntentType
    for j in list(root.asBuiltJoints):
        j.deleteMe()
    while root.occurrences.count:
        root.occurrences.item(0).deleteMe()
    build_base()
    build_turret()
    build_upper_arm()
    build_forearm()
    build_wrist()
    if joints:
        build_joints()


def report():
    for o in root.allOccurrences:
        for b in o.component.bRepBodies:
            bb = b.createForAssemblyContext(o).boundingBox
            print('%-44s min(%.1f %.1f %.1f) max(%.1f %.1f %.1f) vol %.1f cm3' % (
                o.fullPathName + '/' + b.name, bb.minPoint.x / MM, bb.minPoint.y / MM, bb.minPoint.z / MM,
                bb.maxPoint.x / MM, bb.maxPoint.y / MM, bb.maxPoint.z / MM, b.volume))


def run(_context: str):
    global design, root
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    doc.name = 'ULNA Compact'
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    build_all()
    app.activeViewport.fit()
