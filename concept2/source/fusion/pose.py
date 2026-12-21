POSE = {"J1 base yaw": 35, "J2 shoulder": -28, "J3 elbow": -78, "J4 wrist pitch": -58, "J5 wrist roll": 0, "J6 gripper": 12}
def run(_context: str):
    root = D().rootComponent
    for n, v in POSE.items():
        root.asBuiltJoints.itemByName(n).jointMotion.rotationValue = math.radians(v)
    t = [o for o in root.occurrences if o.component.name.startswith("P8")][0].transform2
    t7 = [o for o in root.occurrences if o.component.name.startswith("P7")][0].transform2
    print("P7", [round(x, 2) for x in t7.asArray()[:3]], "P8", [round(x, 2) for x in t.asArray()[:3]])
    fit_view()
