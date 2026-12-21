"""Resolve Bambu system profiles (inherits chain), apply ULNA settings, slice STLs, report time + filament."""
import json, os, re, subprocess, sys, zipfile, glob
R = "/Applications/BambuStudio.app/Contents/Resources/profiles/BBL"
BIN = "/Applications/BambuStudio.app/Contents/MacOS/BambuStudio"
def find(kind, name):
    p = os.path.join(R, kind, name + ".json")
    if os.path.exists(p): return p
    hits = glob.glob(os.path.join(R, "**", name + ".json"), recursive=True)
    if not hits: raise SystemExit(f"profile not found: {kind}/{name}")
    return hits[0]
def resolve(kind, name):
    d = json.load(open(find(kind, name)))
    if d.get("inherits"):
        base = resolve(kind, d["inherits"]); base.update(d); d = base
    return d
def flat(kind, name, over, out):
    d = resolve(kind, name); d.update(over)
    d["inherits"] = name; d["from"] = "User"; d["name"] = name + " ULNA"
    key = {"machine": "printer_settings_id", "process": "print_settings_id", "filament": "filament_settings_id"}[kind]
    d[key] = [name + " ULNA"] if kind == "filament" else name + " ULNA"
    json.dump(d, open(out, "w"), indent=1); return out
def slice_one(stl, tag, proc_over, outdir, proc="0.20mm Standard @BBL X1C"):
    os.makedirs(outdir, exist_ok=True)
    m = flat("machine", "Bambu Lab X1 Carbon 0.4 nozzle", {}, os.path.join(outdir, "m.json"))
    p = flat("process", proc, proc_over, os.path.join(outdir, f"p_{tag}.json"))
    f = flat("filament", "Bambu PETG Basic @BBL X1C", {}, os.path.join(outdir, "f.json"))
    out3 = os.path.join(outdir, tag + ".3mf")
    r = subprocess.run([BIN, "--orient", "0", "--arrange", "1", "--load-settings", f"{m};{p}", "--load-filaments", f,
                        "--slice", "0", "--export-3mf", os.path.basename(out3), "--outputdir", outdir, stl], capture_output=True, text=True, timeout=900)
    if not os.path.exists(out3):
        print(tag, "FAILED", r.returncode, r.stdout[-800:], r.stderr[-800:]); return None
    z = zipfile.ZipFile(out3)
    info = z.read("Metadata/slice_info.config").decode()
    t = int(re.search(r'key="prediction" value="(\d+)"', info).group(1))
    w = float(re.search(r'key="weight" value="([\d.]+)"', info).group(1))
    return t, w
if __name__ == "__main__":
    stls, outdir, mode = sys.argv[1], sys.argv[2], sys.argv[3]
    PROC = {"fast": "0.28mm Extra Draft @BBL X1C"}.get(mode, "0.20mm Standard @BBL X1C")
    over = {"fast": {"wall_loops": "3", "sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid",
                     "top_shell_layers": "3", "bottom_shell_layers": "3", "enable_support": "1",
                     "support_type": "tree(auto)", "support_on_build_plate_only": "1", "curr_bed_type": "Textured PEI Plate"},
            "standard": {"wall_loops": "4", "sparse_infill_density": "35%", "sparse_infill_pattern": "gyroid",
                         "top_shell_layers": "5", "bottom_shell_layers": "5", "enable_support": "1",
                         "support_type": "tree(auto)", "support_on_build_plate_only": "1", "curr_bed_type": "Textured PEI Plate"},
            "light": {"wall_loops": "3", "sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid",
                      "top_shell_layers": "4", "bottom_shell_layers": "3", "enable_support": "1",
                      "support_type": "tree(auto)", "support_on_build_plate_only": "1", "curr_bed_type": "Textured PEI Plate"}}[mode]
    tot_t = tot_w = 0
    for stl in sorted(glob.glob(stls)):
        tag = os.path.basename(stl).replace(".stl", "") + "_" + mode
        res = slice_one(stl, tag, over, outdir, PROC)
        if res:
            t, w = res; tot_t += t; tot_w += w
            print(f"{tag:32s} {t/3600:5.2f} h  {w:6.1f} g")
    print(f"TOTAL {mode}: {tot_t/3600:.1f} h, {tot_w:.0f} g")
