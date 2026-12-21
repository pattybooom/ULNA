import os
STEP = int(os.environ.get("STEP", "6")) if False else STEPNUM
def run(_context: str):
    d = D(); root = d.rootComponent
    order = ["P1", "P2", "P3", "P4", "P5", "P6"]
    for j in root.asBuiltJoints: j.jointMotion.rotationValue = 0
    vis = order[:STEP]
    bb = None
    for o in root.occurrences:
        on = o.component.name[:2] in vis
        o.isLightBulbOn = on
        if on:
            b = o.boundingBox
            if bb is None: bb = b.copy()
            else: bb.combine(b)
    c = adsk.core.Point3D.create((bb.minPoint.x + bb.maxPoint.x) / 2, (bb.minPoint.y + bb.maxPoint.y) / 2, (bb.minPoint.z + bb.maxPoint.z) / 2)
    vp = app.activeViewport; cam = vp.camera
    cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    cam.target = c
    cam.eye = adsk.core.Point3D.create(c.x + 40, c.y - 55, c.z + 25)
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
    cam.isFitView = True; cam.isSmoothTransition = False
    vp.camera = cam
