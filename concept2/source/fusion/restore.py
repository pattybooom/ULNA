POSE = {"J1 base yaw": 35, "J2 shoulder": -28, "J3 elbow": -78, "J4 wrist pitch": -58, "J5 wrist roll": 65}
def run(_context: str):
    d = D(); root = d.rootComponent
    for o in root.occurrences:
        o.isLightBulbOn = True
        for b in o.component.bRepBodies:
            b.isLightBulbOn = not b.name.startswith("tool")
    for n, v in POSE.items(): root.asBuiltJoints.itemByName(n).jointMotion.rotationValue = math.radians(v)
    if d.snapshots.hasPendingSnapshot: d.snapshots.add()
    vp = app.activeViewport; cam = vp.camera
    cam.target = adsk.core.Point3D.create(13, 4, 19); cam.eye = adsk.core.Point3D.create(75, -66, 43)
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1); cam.isFitView = True; cam.isSmoothTransition = False; vp.camera = cam
    print("restored")
