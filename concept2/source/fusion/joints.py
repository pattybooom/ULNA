def occ_of(name):
    for o in D().rootComponent.occurrences:
        if o.component.name == name: return o
    raise Exception(name)

def run(_context: str):
    root = D().rootComponent
    for m in list(root.motionLinks): m.deleteMe()
    for j in list(root.asBuiltJoints): j.deleteMe()
    for s_ in list(root.sketches):
        if s_.name == "joint origins": s_.deleteMe()
    for o in root.occurrences:
        o.transform2 = adsk.core.Matrix3D.create()
    if D().snapshots.hasPendingSnapshot: D().snapshots.add()
    sk = root.sketches.add(root.yZConstructionPlane); sk.name = "joint origins"; sk.isVisible = False
    JD = adsk.fusion.JointDirections
    W = {"X": JD.ZAxisJointDirection, "Y": JD.YAxisJointDirection, "Z": JD.XAxisJointDirection}
    spec = [("J1 base yaw", "P2 Shoulder Turret", "P1 Base", (0, 0, 44), "Z"),
            ("J2 shoulder", "P3 Upper Arm", "P2 Shoulder Turret", (0, 0, 70), "Y"),
            ("J3 elbow", "P4 Forearm", "P3 Upper Arm", (0, 0, 210), "Y"),
            ("J4 wrist pitch", "P5 Wrist", "P4 Forearm", (0, 0, 330), "Y"),
            ("J5 wrist roll", "P6 End Effector (fixed jaws)", "P5 Wrist", (0, 0, 396), "Z")]
    lim = {"J2 shoulder": (-100, 100), "J3 elbow": (-85, 85), "J4 wrist pitch": (-70, 70)}
    for nm, a, b, p, ax in spec:
        pt = sk.sketchPoints.add(sk.modelToSketchSpace(P(*p)))
        ji = root.asBuiltJoints.createInput(occ_of(a), occ_of(b), adsk.fusion.JointGeometry.createByPoint(pt))
        ji.setAsRevoluteJointMotion(W[ax])
        j = root.asBuiltJoints.add(ji); j.name = nm
        if nm in lim:
            L = j.jointMotion.rotationLimits
            L.isMinimumValueEnabled = True; L.minimumValue = math.radians(lim[nm][0])
            L.isMaximumValueEnabled = True; L.maximumValue = math.radians(lim[nm][1])
    # probe axis: rotate J2 and read P3 transform
    j2 = root.asBuiltJoints.itemByName("J2 shoulder")
    j2.jointMotion.rotationValue = math.radians(30)
    m = occ_of("P3 Upper Arm").transform2
    print("P3 matrix", [round(x, 3) for x in m.asArray()])
    j2.jointMotion.rotationValue = 0
