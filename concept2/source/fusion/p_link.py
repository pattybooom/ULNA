def build(name, z0, L, servo_label, gap=27.5, tab=34):
    c, occ = fresh(name)
    a = math.radians(25); A = (25 * math.cos(a), 0, z0 + 25 * math.sin(a))
    B, C = (13, 0, z0 + 0.45 * L), (16, 0, z0 + L - 38)
    Dp = (21 * math.cos(math.radians(30)), 0, z0 + L - 10.5)
    m = lambda p: (-p[0], p[1], p[2])
    prof = [A, B, C, Dp, ("A", (0, 0, z0 + L + 21), m(Dp)), m(C), m(B), m(A), ("A", (0, 0, z0 - 25), A)]
    sk = path_sketch(c, c.xZConstructionPlane, prof, "link profile")
    lk = extrude_sym(c, biggest(sk), 41, name + " shell (white)", SHELL)
    chamfer(c, edges(lk, lambda e: in_yplane(20.5)(e) or in_yplane(-20.5)(e)), 2.0)
    ck = clevis_and_cheeks(c, z0, tab, name + " cheeks")
    combine(c, lk, [ck], "join")
    S0 = (0, 0, z0 + L)
    s1, s2 = z0 + 0.36 * L, z0 + L - 40
    items = [(cyl((0, -21, z0), (0, 21, z0), gap), "tool gap", None),
             (servo_temp(S0, (0, 1, 0), (0, 0, -1), 0.3), "tool pocket", None),
             (cyl((0, -25, z0 + L), (0, 25, z0 + L), 12.5), "tool horn holes", None)]
    for sg in (1, -1):
        items += [(stadium((0, sg * 20.5, s1), (0, sg * 20.5, s2), 4.2, (0, sg, 0), 2.4), "tool slot", None),
                  (stadium((0, sg * 19.8, s1), (0, sg * 19.8, s2), 3.6, (0, sg, 0), 1.0), name + " light strip", LED)]
    items += cheek_deco(c, z0, name)
    items += servo_parts(S0, (0, 1, 0), (0, 0, -1), servo_label)
    bs = addtemp(c, items)
    tools = [b for b in bs if b.name.startswith("tool")]
    combine(c, lk, tools)
    combine(c, lk, [b for b in c.bRepBodies if "joint cap" in b.name or "light" in b.name], keep=True)
    print(name, "bodies", len(list(c.bRepBodies)), "health", lk.isValid)
