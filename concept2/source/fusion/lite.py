# ULNA concept 2 LITE: same joints, servos and screws as rev B, reshaped to print in ~2 h.
# Run with lib.py prepended (see run.sh). Creates a NEW document; the stylised model is untouched.
# Zero pose, mm, Z up. Joint axes: J1 Z at origin, J2 Y at z=70, J3 Y at z=210, J4 Y at z=330, J5 Z (horn face z=396.5).
# Every link = open U-channel body (prints on its back, no supports) + 2 flat side plates (print flat)
# held by 2 x M3x12 each. Plates sit at |y| 21..25 (rev B cheeks: 21..26); bodies stay inside |y| <= 21.

def bx(x0, x1, y0, y1, z0, z1):
    return box(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), x1 - x0, y1 - y0, z1 - z0)
def cy_y(x, z, r, y0, y1): return cyl((x, y0, z), (x, y1, z), r)
def cy_z(x, y, r, z0, z1): return cyl((x, y, z0), (x, y, z1), r)
def half(p, n, s=400.0):
    """big box filling the half-space on side n of the plane through p"""
    L = math.sqrt(sum(v * v for v in n)); n = tuple(v / L for v in n)
    w = (0, 1, 0) if abs(n[1]) < 0.9 else (1, 0, 0)
    c = tuple(p[i] + n[i] * s / 2 for i in range(3))
    return box(c, s, s, s, n, w)

PIL, CLR, CB = 1.25, 1.7, 3.0          # M3 pilot (self-tapping), M3 clearance, counterbore radius
PT = 2.4                               # side plate thickness (plates sit at |y| 21..23.4); pan-head screws, no counterbores

def screw_y(x, z, y_in, y_out):
    """clearance + counterbore through a plate whose outer face is y_out"""
    sg = 1 if y_out > y_in else -1
    return cy_y(x, z, CLR, y_in - sg, y_out + sg)

def plate(J0, x0, x1, ztop, zs, horn, rhub=11.0):
    """flat side plate: hub disc on the parent joint + strap; horn side (+y) or idle side (-y)"""
    y0, y1 = (21.0, 21.0 + PT) if horn else (-21.0 - PT, -21.0)
    yo, yi = (y1, y0) if horn else (y0, y1)
    p = U(cy_y(0, J0, rhub, y0, y1), bx(x0, x1, y0, y1, J0, ztop))
    tools = [screw_y(0, J0, yi, yo)]                                # centre (horn screw / idle hub screw)
    if horn:
        for i in range(4):
            a = math.radians(45 + 90 * i)
            tools.append(screw_y(7 * math.cos(a), J0 + 7 * math.sin(a), yi, yo))
    for (x, z) in zs:
        tools.append(screw_y(x, z, yi, yo))
    for t in tools: SUB(p, t)
    return p

def link_body(J1, zs, xs=-5.0):
    """servo pocket + 2 screw blocks; the side plates carry the link length"""
    zb = J1 - 58.0
    b = U(bx(-15.05, 12.65, -21, 21, zb, J1 - 14),
          bx(-15.05, 12.65, -20.5, 20.5, J1 - 14, J1 + 12.8),
          SUB(cy_y(0, J1, 21, -20.5, 20.5), bx(-40, -15.05, -30, 30, J1 - 40, J1 + 40), bx(15, 40, -30, 30, J1 - 40, J1 + 40)))
    SUB(b, bx(-12.65, 40, -17.8, 17.8, zb - 1, J1 - 37.8),            # lower channel (open front and bottom)
        bx(-12.65, 40, -17.8, 17.8, J1 - 35.4, J1 + 40),               # servo pocket (slides in from +x; open top)
        cy_y(0, J1, 12.5, -25, 25),                                    # horn / hub holes
        bx(0, 40, 15, 25, J1 - 4, J1 + 4), bx(0, 40, -25, -15, J1 - 6.5, J1 + 6.5),   # spline / hub slots
        bx(0, 40, -7, 7, J1 - 38.5, J1 - 35),                          # cable notch in the seat rib
        bx(-16, -12, -9, 9, J1 - 54, J1 - 41), bx(-16, -12, -11, 11, J1 - 32, J1 + 6))   # back-wall windows
    for z in zs:
        for sg in (1, -1):
            U(b, bx(-12.65, 0, min(sg * 12, sg * 17.8), max(sg * 12, sg * 17.8), z - 5, z + 5))
        SUB(b, cy_y(xs, z, PIL, -22, 22))
    return b

def servo_ref(S, a, u, label):
    return [(t, n, None) for (t, n, ap) in servo_parts(S, a, u, label)]

def run(_context: str):
    if app.activeDocument.name != "ULNA Concept 2 - Lite":      # re-runs rebuild in place
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        doc.name = "ULNA Concept 2 - Lite"
    d = D(); d.designType = adsk.fusion.DesignTypes.ParametricDesignType
    d.unitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    for o in list(d.rootComponent.occurrences): o.deleteMe()

    # ---------------- L1 base: servo sleeve + 4 spokes with M6 holes ----------------
    b = U(bx(-37.8, 12.8, -15.05, 15.05, 0, 24))
    for i in range(4):
        a = math.radians(45 + 90 * i); ca, sa = math.cos(a), math.sin(a)
        U(b, box((28 * ca, 28 * sa, 1.5), 56, 8, 3, (ca, sa, 0), (-sa, ca, 0)), cy_z(56 * ca, 56 * sa, 7, 0, 3))
    SUB(b, bx(-35.4, 10.4, -12.65, 12.65, 6, 25), bx(-33, 8, -10, 10, -1, 7), bx(-39, -35, -7, 7, 3, 20))
    for i in range(4):
        a = math.radians(45 + 90 * i); SUB(b, cy_z(56 * math.cos(a), 56 * math.sin(a), 3.25, -1, 5))
    parts = [("L1 Base", [(b, "L1 base", SHELL)], servo_ref((0, 0, 23.5), (0, 0, 1), (-1, 0, 0), "Servo J1"))]

    # ---------------- L2 shoulder turret: open-top cradle on the turntable ----------------
    t = SUB(bx(-38.6, 13, -20.3, 20.3, 48, 80), half((-33.6, 0, 53), (-1, 0, -1)), half((11.5, 0, 49.5), (1, 0, -1)))
    U(t, bx(-28.6, 10, -20.3, 20.3, 44, 48.2))                      # turntable = full footprint (no overhang)
    SUB(t, bx(-35.4, 10.4, -17.8, 17.8, 57.35, 100), bx(-28, 8, -15.5, 15.5, 48, 58), bx(-33, -27, -15.5, 15.5, 55, 58),
        cy_y(0, 70, 12.5, -25, 25), bx(-4, 4, 15, 25, 70, 100), bx(-6.5, 6.5, -25, -15, 70, 100),
        cy_z(0, 0, 10.3, 43, 44.6), cy_z(0, 0, 3, 43, 52), bx(-25, -10, -15, 15, 43, 49))
    for i in range(4):
        a = math.radians(45 + 90 * i); x, y = 7 * math.cos(a), 7 * math.sin(a)
        SUB(t, cy_z(x, y, CLR, 43, 52), cy_z(x, y, CB, 47, 52))
    parts.append(("L2 Shoulder Turret", [(t, "L2 turret", SHELL)], servo_ref((0, 0, 70), (0, 1, 0), (-1, 0, 0), "Servo J2")))

    # ---------------- L3 upper arm / L4 forearm ----------------
    for name, J0, J1, sv in (("L3 Upper Arm", 70, 210, "Servo J3"), ("L4 Forearm", 210, 330, "Servo J4")):
        tag = name.split(" ")[0]
        zs = (J1 - 52, J1 - 43)
        bd = link_body(J1, zs)
        pts = [(-5.0, z) for z in zs]
        ph = plate(J0, -12, 2, J1 - 16, pts, True)                      # plate ends 16 mm below the next joint
        pi = plate(J0, -12, 2, J1 - 16, pts, False)
        parts.append((name, [(bd, tag + " body", SHELL), (ph, tag + " plate horn side", DARK), (pi, tag + " plate idle side", DARK)],
                      servo_ref((0, 0, J1), (0, 1, 0), (0, 0, -1), sv)))

    # ---------------- L5 wrist: J5 servo tube with side ribs + 2 plates on J4 ----------------
    J4 = 330.0; zs5 = (362.0, 379.0)
    w = U(bx(-37.8, 12.8, -15.05, 15.05, 355.3, 384))
    U(w, bx(-6, 4, -21, 21, 355.3, 384))                           # side ribs for the plate screws (prints upright, no overhang)
    SUB(w, bx(-35.4, 10.4, -12.65, 12.65, 357.7, 400), cy_z(0, 0, 7, 354, 358), bx(-39, -35, -7, 7, 357.7, 372))
    for z in zs5:
        SUB(w, cy_y(-1, z, PIL, 15.5, 22), cy_y(-1, z, PIL, -22, -15.5))
    pts5 = [(-1.0, z) for z in zs5]
    parts.append(("L5 Wrist", [(w, "L5 wrist body", SHELL), (plate(J4, -8, 6, 386, pts5, True), "L5 plate horn side", DARK),
                               (plate(J4, -8, 6, 386, pts5, False), "L5 plate idle side", DARK)],
                  servo_ref((0, 0, 375.5), (0, 0, 1), (-1, 0, 0), "Servo J5")))

    # ---------------- L6 end effector (rev B P6, unchanged geometry) ----------------
    z0 = 330
    fl = cyl((0, 0, z0 + 66), (0, 0, z0 + 70.5), 17)
    U(fl, box((0, 0, z0 + 75.25), 18, 36, 9.5))
    for sg in (1, -1):
        k = -sg; y0 = sg * 13.0; v0 = z0 + 79
        # jaw: 8 mm thick (x), simplified to boxes matching the rev B profile envelope
        U(fl, box((0, y0 + k * 0, v0 + 3), 8, 10, 6), box((0, y0 + k * 2.5, v0 + 17), 8, 10, 22),
          box((0, y0 + k * 2.5, v0 + 27), 8, 8, 2))
        SUB(fl, cyl((-5, y0 + k * 1.5, v0 + 23), (5, y0 + k * 1.5, v0 + 23), 1.4))
    SUB(fl, cy_z(0, 0, 10.3, z0 + 65.9, z0 + 66.7))
    for i in range(4):
        a = math.radians(45 + 90 * i); x, y = 7 * math.cos(a), 7 * math.sin(a)
        SUB(fl, cy_z(x, y, CLR, z0 + 65, z0 + 81))
    parts.append(("L6 End Effector", [(fl, "L6 end effector", SHELL)], []))

    for cname, prints, servos in parts:
        c, occ = comp(cname)
        addtemp(c, prints + servos)
        for bd in c.bRepBodies:
            if bd.name.startswith("Servo"): look(bd, SERVO)
    fit_view()
    for o in d.rootComponent.occurrences:
        for bd in o.component.bRepBodies:
            if not bd.name.startswith("Servo"):
                print(f"{bd.name:24s} {bd.volume:6.1f} cm3")
