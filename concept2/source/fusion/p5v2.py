def run(_context: str):
    z0 = 330; cx, d, R = -12.5, 10.2, 19.0
    c, occ = fresh("P5 Wrist")
    ck = clevis_and_cheeks(c, z0, 36, "P5 cheeks")
    cart = addtemp(c, [(obround(cx, d, R, z0 + 25, z0 + 64), "P5 wrist cartridge (white)", SHELL)])[0]
    top = edges(cart, lambda e: in_zplane(z0 + 64)(e))
    chamfer(c, top, 2.0)
    combine(c, cart, [ck], "join")
    S0 = (0, 0, z0 + 45.5)
    items = [(cyl((0, -21, z0), (0, 21, z0), 25.5), "tool gap", None),
             (box((0, 0, z0 - 15), 60, 42, 30), "tool lower gap", None),
             (servo_temp(S0, (0, 0, 1), (-1, 0, 0), 0.3), "tool pocket", None),
             (cyl((0, 0, z0 + 58), (0, 0, z0 + 66), 12), "tool horn hole", None),
             (obround_ring(cx, d, R + 4, R - 1.4, z0 + 53, z0 + 56.5), "tool ring groove", None),
             (obround_ring(cx, d, R - 0.15, R - 1.4, z0 + 53.1, z0 + 56.4), "P5 red ring", LED)]
    items += cheek_deco(c, z0, "P5")
    items += servo_parts(S0, (0, 0, 1), (-1, 0, 0), "Servo J5 STS3215")
    bs = addtemp(c, items)
    combine(c, cart, [b for b in bs if b.name.startswith("tool")])
    combine(c, cart, [b for b in c.bRepBodies if "joint cap" in b.name or "ring" in b.name or b.name == "Servo J5 STS3215"], keep=True)
    print("P5 v2 ok", [b.name for b in c.bRepBodies])
