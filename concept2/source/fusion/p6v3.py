def run(_context: str):
    z0 = 330
    root = D().rootComponent
    for j in list(root.asBuiltJoints): j.deleteMe()
    for m in list(root.motionLinks): m.deleteMe()
    for o in list(root.occurrences):
        if o.component.name in ("P6 Palm", "P7 Finger (driven)", "P8 Finger (idler)"):
            o.deleteMe()
    c, occ = fresh("P6 End Effector (fixed jaws)")
    fl, br = addtemp(c, [(cyl((0, 0, z0 + 66), (0, 0, z0 + 70.5), 17), "P6 tool flange (graphite)", DARK),
                         (box((0, 0, z0 + 75.25), 18, 36, 9.5), "P6 jaw body (white)", SHELL)])
    chamfer(c, list(fl.edges), 0.8)
    chamfer(c, edges(br, lambda e: not in_zplane(z0 + 70.5)(e)), 1.6)
    bodies = []
    for sg in (1, -1):
        k = -sg; y0 = sg * 13.0; v0 = z0 + 79
        T = lambda t, v: (0, y0 + k * t, v0 + v)
        prof = [T(-5, 0), T(5, 0), T(5, 6), T(7.5, 11), T(7.5, 26), T(5.5, 28), T(-0.5, 28), T(-2.5, 26), T(-2.5, 11), T(-5, 6)]
        sk = path_sketch(c, c.yZConstructionPlane, prof, "jaw " + ("R" if sg > 0 else "L"))
        jb = extrude_sym(c, biggest(sk), 8, "jaw", SHELL)
        chamfer(c, edges(jb, lambda e: in_xplane(4)(e) or in_xplane(-4)(e)), 0.8)
        bodies.append(jb)
        pad, hole = addtemp(c, [(box(T(7.4, 18.5), 1.6, 12, 8.4, (0, k, 0), (0, 0, 1)), "P6 grip pad " + ("R" if sg > 0 else "L"), RUBBER),
                                (cyl((-5, y0 + k * 1.5, v0 + 23), (5, y0 + k * 1.5, v0 + 23), 1.4), "tool hole", None)])
        combine(c, jb, [hole])
        combine(c, jb, [pad], keep=True)
    combine(c, br, bodies, "join")
    rec = addtemp(c, [(cyl((0, 0, z0 + 65.9), (0, 0, z0 + 66.7), 10.3), "tool horn recess", None)])
    combine(c, fl, rec)
    print([b.name for b in c.bRepBodies])
