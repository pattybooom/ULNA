import adsk.core, adsk.fusion, math
app = adsk.core.Application.get()
FT = adsk.fusion.FeatureOperations

def D(): return adsk.fusion.Design.cast(app.activeProduct)
def P(x, y, z): return adsk.core.Point3D.create(x / 10, y / 10, z / 10)
def Vec(x, y, z): return adsk.core.Vector3D.create(x, y, z)
def VI(mm): return adsk.core.ValueInput.createByReal(mm / 10)
def TB(): return adsk.fusion.TemporaryBRepManager.get()
def OC(items):
    c = adsk.core.ObjectCollection.create()
    for i in items: c.add(i)
    return c

def comp(name):
    root = D().rootComponent
    for o in root.occurrences:
        if o.component.name == name:
            return o.component, o
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ.component, occ

def body(c, name):
    for b in c.bRepBodies:
        if b.name == name: return b
    raise Exception("no body " + name)

# ---------- appearances ----------
def look(b, name):
    d = D(); a = d.appearances.itemByName(name)
    if not a:
        lib = app.materialLibraries.itemByName("Fusion Appearance Library")
        a = d.appearances.addByCopy(lib.appearances.itemByName(name), name)
    b.appearance = a
SHELL = "Plastic - Glossy (White)"
DARK = "Paint - Metallic (Dark Grey)"
CAP = "Plastic - Glossy (Black)"
LED = "LED (Red)"
SMOKE = "Plastic - Translucent Glossy (Gray)"
SERVO = "Plastic - Matte (Black)"
ALU = "Aluminum - Anodized Glossy (Grey)"
STEEL = "Stainless Steel - Satin"
CARBON = "Carbon Fiber - Plain"
RUBBER = "Plastic - Matte (Black)"

# ---------- temp brep primitives (mm, world/zero-pose coords) ----------
def cyl(p1, p2, r): return TB().createCylinderOrCone(P(*p1), r / 10, P(*p2), r / 10)
def cone(p1, r1, p2, r2): return TB().createCylinderOrCone(P(*p1), r1 / 10, P(*p2), r2 / 10)
def box(c, L, W, H, ldir=(1, 0, 0), wdir=(0, 1, 0)):
    return TB().createBox(adsk.core.OrientedBoundingBox3D.create(P(*c), Vec(*ldir), Vec(*wdir), L / 10, W / 10, H / 10))
def tube(p1, p2, ri, ro):
    a = cyl(p1, p2, ro); TB().booleanOperation(a, cyl(p1, p2, ri), adsk.fusion.BooleanTypes.DifferenceBooleanType); return a
def U(a, *bs):
    for b in bs: TB().booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a
def SUB(a, *bs):
    for b in bs: TB().booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a
def stadium(p1, p2, w, n, depth):
    """slot between p1,p2 (mm) of width w, cut depth along normal n (unit tuple), centred on p1-p2 line"""
    import math as m
    d = [p2[i] - p1[i] for i in range(3)]; L = m.sqrt(sum(x * x for x in d)); u = [x / L for x in d]
    c = [(p1[i] + p2[i]) / 2 for i in range(3)]
    wv = [u[1] * n[2] - u[2] * n[1], u[2] * n[0] - u[0] * n[2], u[0] * n[1] - u[1] * n[0]]
    b = box(c, L, w, depth, tuple(u), tuple(wv))
    for e in (p1, p2):
        a1 = tuple(e[i] - n[i] * depth / 2 for i in range(3)); a2 = tuple(e[i] + n[i] * depth / 2 for i in range(3))
        U(b, cyl(a1, a2, w / 2))
    return b

def addtemp(c, items):
    """items: list of (tempBody, name, appearance) -> real bodies (one base feature)"""
    bf = c.features.baseFeatures.add(); bf.startEdit()
    for t, n, a in items:
        c.bRepBodies.add(t, bf)
    bf.finishEdit()
    out = []
    for i, (t, n, a) in enumerate(items):
        b = bf.bodies.item(i); b.name = n
        if a: look(b, a)
        out.append(b)
    bf.name = "prims " + items[0][1]
    return out

def combine(c, target, tools, op="cut", keep=False):
    ci = c.features.combineFeatures.createInput(target, OC(tools))
    ci.operation = {"cut": FT.CutFeatureOperation, "join": FT.JoinFeatureOperation, "int": FT.IntersectFeatureOperation}[op]
    ci.isKeepToolBodies = keep
    return c.features.combineFeatures.add(ci)

# ---------- sketch prisms ----------
def path_sketch(c, plane, segs, name=None):
    """segs: list of points (x,y,z) mm; an item ('A', mid, end) makes a 3-pt arc. closed."""
    sk = c.sketches.add(plane)
    if name: sk.name = name
    S = lambda p: sk.modelToSketchSpace(P(*p))
    lines, arcs = sk.sketchCurves.sketchLines, sk.sketchCurves.sketchArcs
    start = segs[0]; cur = start
    tail = segs[1:]
    last = tail[-1][2] if (isinstance(tail[-1], tuple) and tail[-1] and tail[-1][0] == "A") else tail[-1]
    if tuple(last) != tuple(start): tail = tail + [start]
    for s in tail:
        if isinstance(s, tuple) and s and s[0] == "A":
            arcs.addByThreePoints(S(cur), S(s[1]), S(s[2])); cur = s[2]
        else:
            lines.addByTwoPoints(S(cur), S(s)); cur = s
    return sk

def biggest(sk):
    best, ba = None, -1
    for p in sk.profiles:
        a = p.areaProperties().area
        if a > ba: best, ba = p, a
    return best

def extrude_sym(c, prof, total, name, appearance=None):
    ei = c.features.extrudeFeatures.createInput(prof, FT.NewBodyFeatureOperation)
    ei.setSymmetricExtent(VI(total), True)
    f = c.features.extrudeFeatures.add(ei); b = f.bodies.item(0); b.name = name
    if appearance: look(b, appearance)
    return b

def edges(b, pred):
    return [e for e in b.edges if pred(e)]
def bbox_mm(e):
    bb = e.boundingBox; return (bb.minPoint.x * 10, bb.minPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.x * 10, bb.maxPoint.y * 10, bb.maxPoint.z * 10)
def in_yplane(y0, tol=0.02):
    return lambda e: abs(bbox_mm(e)[1] - y0) < tol and abs(bbox_mm(e)[4] - y0) < tol
def in_xplane(x0, tol=0.02):
    return lambda e: abs(bbox_mm(e)[0] - x0) < tol and abs(bbox_mm(e)[3] - x0) < tol
def in_zplane(z0, tol=0.02):
    return lambda e: abs(bbox_mm(e)[2] - z0) < tol and abs(bbox_mm(e)[5] - z0) < tol

def chamfer(c, es, d):
    if not es: return None
    ci = c.features.chamferFeatures.createInput2()
    ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(OC(es), VI(d), True)
    return c.features.chamferFeatures.add(ci)
def fillet(c, es, r):
    if not es: return None
    fi = c.features.filletFeatures.createInput()
    fi.edgeSetInputs.addConstantRadiusEdgeSet(OC(es), VI(r), True)
    return c.features.filletFeatures.add(fi)

# ---------- servo (STS3215 / STS3250 envelope) ----------
SL, SW, SH = 45.2, 24.7, 35.0
def _frame(S, a, u):
    w = (a[1] * u[2] - a[2] * u[1], a[2] * u[0] - a[0] * u[2], a[0] * u[1] - a[1] * u[0])
    return w
def servo_temp(S, a, u, clr=0.0):
    """S: shaft point on servo mid-plane; a: shaft dir (to horn); u: dir from shaft to far end of case"""
    c = tuple(S[i] + u[i] * 12.5 for i in range(3))
    return box(c, SL + 2 * clr, SH + 2 * clr, SW + 2 * clr, u, a)
def servo_parts(S, a, u, label):
    case = servo_temp(S, a, u)
    hub = cyl(tuple(S[i] - a[i] * 17.4 for i in range(3)), tuple(S[i] - a[i] * 20.5 for i in range(3)), 6)
    U(case, hub)
    horn = cyl(tuple(S[i] + a[i] * 17.4 for i in range(3)), tuple(S[i] + a[i] * 21 for i in range(3)), 10)
    return [(case, label, SERVO), (horn, label + " horn", ALU)]

def fresh(name):
    root = D().rootComponent
    for o in list(root.occurrences):
        if o.component.name == name:
            o.deleteMe()
    return comp(name)

def vr(v):  # vertex radius from Z axis (mm)
    g = v.geometry; return math.hypot(g.x * 10, g.y * 10)

def cheek_deco(c, zc, tag):
    """dark cap + light ring on both outer cheek faces of a clevis at axis (0, y, zc)"""
    items = []
    for sg in (1, -1):
        items += [(tube((0, sg * 24.9, zc), (0, sg * 27, zc), 19.0, 21.6), "tool ring groove", None),
                  (tube((0, sg * 25.05, zc), (0, sg * 25.9, zc), 19.15, 21.45), tag + " light ring", LED),
                  (cyl((0, sg * 25.5, zc), (0, sg * 27.3, zc), 16.5), tag + " joint cap", CAP)]
    return items

def clevis_and_cheeks(c, z0, tab_top, name):
    a = math.radians(25); A = (25 * math.cos(a), 0, z0 + 25 * math.sin(a)); A2 = (-A[0], 0, A[2])
    sk = path_sketch(c, c.xZConstructionPlane, [A2, ("A", (0, 0, z0 - 25), A), (14, 0, z0 + tab_top), (-14, 0, z0 + tab_top)], name + " cheek")
    ch = extrude_sym(c, biggest(sk), 52, name, SHELL)
    chamfer(c, edges(ch, lambda e: in_yplane(26)(e) or in_yplane(-26)(e)), 1.5)
    return ch

def gear_yz(yp, zp, rp, n, rot):
    ra, rf = rp + rp * 2 / n, rp - rp * 2.5 / n
    pts, pa = [], 2 * math.pi / n
    for i in range(n):
        a = math.radians(rot) + i * pa
        for da, r in ((-0.5, rf), (-0.24, rf), (-0.13, ra), (0.13, ra), (0.24, rf)):
            pts.append((0, yp + r * math.cos(a + da * pa), zp + r * math.sin(a + da * pa)))
    return pts

def fit_view():
    app.activeViewport.fit()

def obround(cx, d, R, z1, z2):
    """capsule-section prism along Z: straight length 2d along X, end radius R"""
    b = box((cx, 0, (z1 + z2) / 2), 2 * d, 2 * R, z2 - z1)
    return U(b, cyl((cx - d, 0, z1), (cx - d, 0, z2), R), cyl((cx + d, 0, z1), (cx + d, 0, z2), R))
def obround_ring(cx, d, Ro, Ri, z1, z2):
    return SUB(obround(cx, d, Ro, z1, z2), obround(cx, d, Ri, z1 - 0.01, z2 + 0.01))
