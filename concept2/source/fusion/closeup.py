SHOW = SHOWLIST
EYE = EYEVEC
HIDE_SERVOS = HIDESV
def run(_context: str):
    d = D(); root = d.rootComponent
    for j in root.asBuiltJoints: j.jointMotion.rotationValue = 0
    bb = None
    for o in root.occurrences:
        on = o.component.name[:2] in SHOW
        o.isLightBulbOn = on
        for b in o.component.bRepBodies:
            if b.name.startswith("Servo"): b.isLightBulbOn = not HIDE_SERVOS
        if on:
            b = o.boundingBox
            if bb is None: bb = b.copy()
            else: bb.combine(b)
    c = adsk.core.Point3D.create((bb.minPoint.x + bb.maxPoint.x) / 2, (bb.minPoint.y + bb.maxPoint.y) / 2, (bb.minPoint.z + bb.maxPoint.z) / 2)
    vp = app.activeViewport; cam = vp.camera
    cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    cam.target = c
    cam.eye = adsk.core.Point3D.create(c.x + EYE[0], c.y + EYE[1], c.z + EYE[2])
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
    cam.isFitView = True; cam.isSmoothTransition = False
    vp.camera = cam
