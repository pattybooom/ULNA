"""Slice a set of STLs as ONE Bambu X1C plate (auto-arranged) and report print time + filament.
usage: bambu_slice_plate.py <out.3mf> [--nozzle=0.4] [--fil=PLA Basic] [--walls=2] [--infill=10] [--shells=3]
                            [--layer=0.28] [--support=0] [--brim=5 (mm, outer brim)] <stl> [stl ...]"""
import sys, os, re, subprocess, zipfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bambu_slice as b
out3 = sys.argv[1]; opt = {"nozzle": "0.4", "fil": "PLA Basic", "walls": "2", "infill": "10", "shells": "3", "layer": "", "support": "0", "brim": ""}
stls = []
for a in sys.argv[2:]:
    if a.startswith("--"): k, v = a[2:].split("=", 1); opt[k] = v
    else: stls.append(a)
nz = opt["nozzle"]; sfx = "" if nz == "0.4" else f" {nz} nozzle"
proc = {"0.4": "0.28mm Extra Draft @BBL X1C", "0.6": "0.42mm Standard @BBL X1C 0.6 nozzle"}[nz]
over = {"wall_loops": opt["walls"], "sparse_infill_density": opt["infill"] + "%", "sparse_infill_pattern": "gyroid",
        "top_shell_layers": opt["shells"], "bottom_shell_layers": opt["shells"], "enable_support": opt["support"],
        "support_type": "tree(auto)", "support_on_build_plate_only": "1", "curr_bed_type": "Textured PEI Plate"}
if opt["layer"]: over["layer_height"] = opt["layer"]
if opt["brim"]: over.update(brim_type="outer_only", brim_width=opt["brim"], brim_object_gap="0.1")
outdir = os.path.dirname(os.path.abspath(out3)); os.makedirs(outdir, exist_ok=True); tag = os.path.basename(out3)[:-4]
m = b.flat("machine", f"Bambu Lab X1 Carbon {nz} nozzle", {}, os.path.join(outdir, tag + "_machine.json"))
p = b.flat("process", proc, over, os.path.join(outdir, tag + "_process.json"))
f = b.flat("filament", f"Bambu {opt['fil']} @BBL X1C" + sfx, {}, os.path.join(outdir, tag + "_filament.json"))
if os.path.exists(out3): os.remove(out3)
r = subprocess.run([b.BIN, "--orient", "0", "--arrange", "1", "--load-settings", f"{m};{p}", "--load-filaments", f,
                    "--slice", "0", "--export-3mf", os.path.basename(out3), "--outputdir", outdir] + stls, capture_output=True, text=True, timeout=1800)
if not os.path.exists(out3): sys.exit("FAILED\n" + r.stdout[-1500:])
info = zipfile.ZipFile(out3).read("Metadata/slice_info.config").decode()
ts = [int(x) for x in re.findall(r'key="prediction" value="(\d+)"', info)]
ws = [float(x) for x in re.findall(r'key="weight" value="([\d.]+)"', info)]
print(f"{tag}: {len(ts)} plate(s), {sum(ts)/3600:.2f} h ({sum(ts)/60:.0f} min), {sum(ws):.0f} g  {opt}")
