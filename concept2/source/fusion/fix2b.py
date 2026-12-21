def run(_context: str):
    c = [o.component for o in D().rootComponent.occurrences if o.component.name.startswith("P6")][0]
    jb = body(c, "P6 jaw body (white)"); fl = body(c, "P6 tool flange (graphite)")
    def holes():
        h = None
        for i in range(4):
            a = math.radians(45 + 90 * i); x, y = 7 * math.cos(a), 7 * math.sin(a)
            t = U(cyl((x, y, 395), (x, y, 412), 1.7), cyl((x, y, 407), (x, y, 412), 3.0))
            h = t if h is None else U(h, t)
        return h
    t1, t2 = addtemp(c, [(holes(), "tool p6 screws", None), (holes(), "tool p6 screws b", None)])
    combine(c, jb, [t1]); combine(c, fl, [t2])
    d = D()
    bad = [d.timeline.item(i).name for i in range(d.timeline.count) if d.timeline.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
    print("unhealthy", bad, "bodies", [b.name for o in d.rootComponent.occurrences for b in o.component.bRepBodies if b.name.startswith("tool")])
