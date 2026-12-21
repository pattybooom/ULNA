import os, re
def run(_context: str):
    d = D(); em = d.exportManager; n = 0
    for o in d.rootComponent.occurrences:
        c = o.component; pre = c.name.split(" ")[0]
        for b in c.bRepBodies:
            if b.name.startswith("Servo") or b.name.startswith("tool") or b.name == "M3 pivot pin": continue
            fn = pre + "__" + re.sub(r"[^A-Za-z0-9]+", "_", b.name.replace(pre, "")).strip("_") + ".stl"
            so = em.createSTLExportOptions(b, "/private/tmp/claude-501/-Users-patrick-Documents-ULNA/90182c2f-b3c8-4de1-a57d-236f2f97b087/scratchpad/stl_raw/" + fn)
            so.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            em.execute(so); n += 1
    em.execute(em.createSTEPExportOptions("/Users/patrick/Documents/ULNA/concept2/3d/ULNA_concept2_stylised.step"))
    em.execute(em.createFusionArchiveExportOptions("/Users/patrick/Documents/ULNA/concept2/3d/ULNA_concept2_stylised.f3d"))
    print("exported", n)
