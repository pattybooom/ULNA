def C(name): return comp(name)[0]
def run(_context: str):
    c = C("P1 Base")
    combine(c, body(c, "P1 flange (graphite)"), [body(c, "Servo J1 STS3215")], keep=True)
    combine(c, body(c, "P1 light ring"), [body(c, "Servo J1 STS3215")], keep=True)
    c = C("P2 Shoulder Turret")
    t = addtemp(c, [(cyl((0, 0, 43.9), (0, 0, 44.7), 10.3), "tool horn recess", None)])
    combine(c, body(c, "P2 turntable (graphite)"), t)
    combine(c, body(c, "P2 turntable (graphite)"), [body(c, "P2 turret shell (white)")], keep=True)
    combine(c, body(c, "P2 turret shell (white)"), [body(c, "P2 light strip")], keep=True)
    for n in ("P3 Upper Arm", "P4 Forearm"):
        c = C(n); sh = body(c, n + " shell (white)")
        combine(c, sh, [b for b in c.bRepBodies if "joint cap" in b.name or "light" in b.name], keep=True)
    c = C("P5 Wrist"); sh = body(c, "P5 wrist shell (white)")
    t = addtemp(c, [(box((0, 0, 330 - 15), 60, 42, 30), "tool lower gap", None)])
    combine(c, sh, t)
    combine(c, sh, [b for b in c.bRepBodies if "joint cap" in b.name or "light" in b.name or b.name == "Servo J5 STS3215"], keep=True)
    c = C("P6 Palm"); sh = body(c, "P6 palm shell (white)"); sv = body(c, "Servo J6 STS3215")
    t = addtemp(c, [(cyl((0, 0, 395.9), (0, 0, 396.7), 10.3), "tool horn recess", None),
                    (box((-10.5, -12.5, 415.35), 8, 6, 6), "tool pin trim", None)])
    combine(c, sh, [t[0]])
    combine(c, body(c, "M3 pivot pin"), [t[1]])
    for n in ("P6 palm shell (white)", "P6 smoked visor", "P6 visor light"):
        combine(c, body(c, n), [sv], keep=True)
    combine(c, sh, [body(c, "P6 smoked visor"), body(c, "P6 visor light"), body(c, "P6 light strip"), body(c, "M3 pivot pin")], keep=True)
    for n in ("P7 Finger (driven)", "P8 Finger (idler)"):
        c = C(n)
        combine(c, body(c, n + " (carbon)"), [body(c, n + " grip pad")], keep=True)
    print("fixed")
