def run(_context: str):
    c, occ = fresh("P1 Base")
    # 12-sided tapered pedestal
    pl = c.constructionPlanes.createInput(); pl.setByOffset(c.xYConstructionPlane, VI(6))
    plane = c.constructionPlanes.add(pl); plane.isLightBulbOn = False
    R = 50.0
    pts = [(R * math.cos(math.radians(15 + 30 * i)), R * math.sin(math.radians(15 + 30 * i)), 6) for i in range(12)]
    sk = path_sketch(c, plane, pts, "pedestal")
    ei = c.features.extrudeFeatures.createInput(biggest(sk), FT.NewBodyFeatureOperation)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(VI(35)), adsk.fusion.ExtentDirections.PositiveExtentDirection,
                        adsk.core.ValueInput.createByString("-8 deg"))
    ped = c.features.extrudeFeatures.add(ei).bodies.item(0); ped.name = "P1 pedestal (white)"; look(ped, SHELL)
    bb = ped.boundingBox
    print("ped bbox mm", [round(v * 10, 1) for v in (bb.minPoint.x, bb.minPoint.z, bb.maxPoint.x, bb.maxPoint.z)])
    S0 = (0, 0, 23.5)
    flange = cyl((0, 0, 0), (0, 0, 6), 65)
    items = [(flange, "P1 flange (graphite)", DARK)]
    items += [(servo_temp(S0, (0, 0, 1), (-1, 0, 0), 0.3), "tool pocket", None),
              (box((-46, 0, 10.5), 14, 8, 9), "tool slot", None),
              (tube((0, 0, 31.5), (0, 0, 34.5), 43.0, 56), "tool groove", None),
              (tube((0, 0, 31.6), (0, 0, 34.4), 43.0, 44.7), "P1 light ring", LED)]
    holes = None
    for i in range(4):
        a = math.radians(45 + 90 * i); x, y = 56 * math.cos(a), 56 * math.sin(a)
        h = U(cyl((x, y, -1), (x, y, 7), 3.25), cyl((x, y, 4.2), (x, y, 7), 5.6))
        holes = h if holes is None else U(holes, h)
    items.append((holes, "tool holes", None))
    items += servo_parts(S0, (0, 0, 1), (-1, 0, 0), "Servo J1 STS3215")
    bs = addtemp(c, items)
    flange, pocket, slot, groove, ring, holes = bs[0], bs[1], bs[2], bs[3], bs[4], bs[5]
    combine(c, ped, [groove]); combine(c, ped, [slot], keep=True); combine(c, ped, [pocket], keep=True)
    combine(c, flange, [slot]); combine(c, flange, [pocket]); combine(c, flange, [holes])
    # chamfers
    chamfer(c, edges(flange, lambda e: abs(bbox_mm(e)[5] - 6) < .02 and bbox_mm(e)[3] > 64), 2.0)
    chamfer(c, edges(flange, lambda e: abs(bbox_mm(e)[5]) < .02 and bbox_mm(e)[3] > 64), 0.8)
    top = edges(ped, lambda e: in_zplane(41)(e) and e.startVertex and min(vr(e.startVertex), vr(e.endVertex)) > 44)
    chamfer(c, top, 1.5)
    combine(c, flange, [body(c, "Servo J1 STS3215")], keep=True)
    combine(c, ring, [body(c, "Servo J1 STS3215")], keep=True)
    print("bodies", [b.name for b in c.bRepBodies])
