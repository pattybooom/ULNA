def C(name):
    for o in D().rootComponent.occurrences:
        if o.component.name.startswith(name): return o.component
    raise Exception(name)

def run(_context: str):
    # P3 / P4: hollow the back half -> 3 mm U-channel (open channel already removes the front half)
    for name, z0, L, gap in (("P3", 70, 140, 41.5), ("P4", 210, 120, 27.5)):
        c = C(name); sh = [b for b in c.bRepBodies if "shell" in b.name][0]
        s0 = gap + 3
        sB = 0.45 * L
        xo = -22.66 + 9.66 * (s0 - 10.57) / (sB - 10.57)          # outer back face at s0
        pts = [(0, 0, z0 + s0), (xo + 3, 0, z0 + s0), (-10, 0, z0 + sB), (-13, 0, z0 + L - 38), (-13, 0, z0 + L - 33), (0, 0, z0 + L - 33)]
        sk = path_sketch(c, c.xZConstructionPlane, pts, "U-channel hollow")
        tool = extrude_sym(c, biggest(sk), 35, "tool hollow")
        combine(c, sh, [tool])
    # P1: hollow pedestal (open underneath) around a solid servo core; cable path from pocket to the rear slot
    c = C("P1"); ped = body(c, "P1 pedestal (white)"); fl = body(c, "P1 flange (graphite)")
    cav = SUB(cyl((0, 0, -1), (0, 0, 38), 40.0), box((-12.5, 0, 20), 51.8, 31.3, 44))
    t = addtemp(c, [(cav, "tool cavity", None), (SUB(cyl((0, 0, -1), (0, 0, 38), 40.0), box((-12.5, 0, 20), 51.8, 31.3, 44)), "tool cavity b", None),
                    (box((-37, 0, 10), 7, 8, 8), "tool cable notch", None)])
    combine(c, ped, [t[0], t[2]])
    combine(c, fl, [t[1]])
    d = D()
    bad = [d.timeline.item(i).name for i in range(d.timeline.count) if d.timeline.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
    print("unhealthy", bad)
    for o in sorted(d.rootComponent.occurrences, key=lambda o: o.component.name):
        cc = o.component
        print(cc.name[:2], round(sum(b.volume for b in cc.bRepBodies if not b.name.startswith("Servo")), 1), "cm3")
