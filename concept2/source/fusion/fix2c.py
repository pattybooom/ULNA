def run(_context: str):
    c = [o.component for o in D().rootComponent.occurrences if o.component.name.startswith("P5")][0]
    sh = body(c, "P5 wrist cartridge (white)")
    t = addtemp(c, [(box((-12.5, 0, 330 + 46.9), 45.8, 25.3, 38.4), "tool open top 2", None)])
    combine(c, sh, t)
    print("ok")
