def run(_context: str):
    c = [o.component for o in D().rootComponent.occurrences if o.component.name.startswith("P1")][0]
    t = addtemp(c, [(box((-37.25, 0, 10), 6.5, 8, 8), "tool cable notch", None)])
    combine(c, body(c, "P1 pedestal (white)"), t)
    d = D()
    print("unhealthy", [d.timeline.item(i).name for i in range(d.timeline.count) if d.timeline.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState])
