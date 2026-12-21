def run(_context: str):
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    doc.name = "ULNA Concept 2 - Stylised"
    d = D(); d.designType = adsk.fusion.DesignTypes.ParametricDesignType
    d.unitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    d.rootComponent.name = "ULNA Arm"
    print("doc", app.activeDocument.name)
