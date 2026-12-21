def run(_context: str):
    c, occ = fresh("P2 Shoulder Turret")
    prof = [(-28.6, 0, 48), (10, 0, 48), (13, 0, 51), (13, 0, 80), (7, 0, 86), (-33, 0, 86), (-38.6, 0, 80.4), (-38.6, 0, 58)]
    sk = path_sketch(c, c.xZConstructionPlane, prof, "turret profile")
    blk = extrude_sym(c, biggest(sk), 38, "P2 turret shell (white)", SHELL)
    S0 = (0, 0, 70)
    disc = cyl((0, 0, 44), (0, 0, 48.2), 20)
    items = [(disc, "P2 turntable (graphite)", DARK),
             (servo_temp(S0, (0, 1, 0), (-1, 0, 0), 0.3), "tool pocket", None),
             (cyl((0, -25, 70), (0, 25, 70), 12.5), "tool horn holes", None),
             (stadium((-28, 0, 86), (0, 0, 86), 4.5, (0, 0, 1), 3.0), "tool slot", None),
             (stadium((-28, 0, 85.0), (0, 0, 85.0), 3.9, (0, 0, 1), 1.4), "P2 light strip", LED)]
    items += servo_parts(S0, (0, 1, 0), (-1, 0, 0), "Servo J2 STS3250")
    bs = addtemp(c, items)
    disc, pocket, holes, slot = bs[0], bs[1], bs[2], bs[3]
    chamfer(c, edges(blk, lambda e: (in_yplane(19)(e) or in_yplane(-19)(e)) and e.geometry.curveType == adsk.core.Curve3DTypes.Line3DCurveType), 1.6)
    combine(c, blk, [pocket, holes, slot])
    chamfer(c, edges(disc, lambda e: abs(bbox_mm(e)[5] - 48.2) < .02 or abs(bbox_mm(e)[2] - 44) < .02), 0.8)
    print([b.name for b in c.bRepBodies])
