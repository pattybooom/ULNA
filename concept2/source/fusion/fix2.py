def C(name):
    for o in D().rootComponent.occurrences:
        if o.component.name.startswith(name): return o.component
    raise Exception(name)

def horn_holes(zc, tag):
    """+y cheek: 4x M3 clearance on PCD 14 + cbore under cap; -y cheek: 1x centre M3 + cbore"""
    h = None
    for i in range(4):
        a = math.radians(45 + 90 * i); x, z = 7 * math.cos(a), zc + 7 * math.sin(a)
        t = U(cyl((x, 20, z), (x, 28, z), 1.7), cyl((x, 23.5, z), (x, 28, z), 3.0))
        h = t if h is None else U(h, t)
    U(h, cyl((0, -20, zc), (0, -28, zc), 1.7), cyl((0, -23.5, zc), (0, -28, zc), 3.0))
    return (h, "tool horn screws " + tag, None)

def spline_slots(zc, x0, x1, axis="x"):
    """slots so the servo's output spline (+y) and idle hub (-y) can slide in along the opening"""
    if axis == "x":
        return [(box(((x0 + x1) / 2, 19.5, zc), x1 - x0, 5, 8), "tool spline slot", None),
                (box(((x0 + x1) / 2, -19.5, zc), x1 - x0, 5, 13), "tool hub slot", None)]
    return [(box((0, 19.5, (x0 + x1) / 2), 8, 5, x1 - x0), "tool spline slot", None),
            (box((0, -19.5, (x0 + x1) / 2), 13, 5, x1 - x0), "tool hub slot", None)]

def run(_context: str):
    # P2: open-top cradle, light strips moved to the rear of the side faces
    c = C("P2"); sh = body(c, "P2 turret shell (white)")
    body(c, "P2 light strip").deleteMe()
    items = [(box((-12.5, 0, 74), 45.8, 35.6, 32), "tool open top", None)] + spline_slots(70, 70, 92, axis="z")
    for sg in (1, -1):
        items += [(stadium((-32, sg * 19, 56), (-32, sg * 19, 78), 4.0, (0, sg, 0), 2.4), "tool side slot", None),
                  (stadium((-32, sg * 18.3, 56), (-32, sg * 18.3, 78), 3.4, (0, sg, 0), 1.0), "P2 light strip", LED)]
    bs = addtemp(c, items)
    combine(c, sh, [b for b in bs if b.name.startswith("tool")])
    combine(c, sh, [b for b in c.bRepBodies if b.name == "P2 light strip"], keep=True)
    # P3 / P4: open channel on the +X face (servo + cable access) and horn-screw holes in the clevis cheeks
    for name, z0, L, gap in (("P3", 70, 140, 41.5), ("P4", 210, 120, 27.5)):
        c = C(name); sh = [b for b in c.bRepBodies if "shell" in b.name][0]
        s0 = gap + 3
        items = [(box((11, 0, z0 + (s0 + L + 10.6) / 2), 22, 35.6, L + 10.6 - s0), "tool open channel", None)]
        items += spline_slots(z0 + L, 0, 22)
        items.append(horn_holes(z0, name))
        bs = addtemp(c, items)
        combine(c, sh, [b for b in bs if b.name.startswith("tool")])
    # P5: servo drops in from the top; horn-screw holes in its cheeks
    c = C("P5"); sh = body(c, "P5 wrist cartridge (white)")
    bs = addtemp(c, [(box((-12.5, 0, 330 + 46.9), 45.8, 25.3, 38.4), "tool open top", None), horn_holes(330, "P5")])
    combine(c, sh, bs)
    d = D()
    bad = [d.timeline.item(i).name for i in range(d.timeline.count) if d.timeline.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
    print("unhealthy", bad)
