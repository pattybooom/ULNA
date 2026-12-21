# ULNA concept 2 — Lite (one-plate, ~2 h print)

A quick-print version of the rev B arm. **The joint positions, axes, servos (5 × ST3215) and the J1–J5 ranges are
unchanged**, so `software/ulna_kinematics.py`, the servo IDs and the wiring all stay the same. The changes are only to the
printed parts: the solid stylised shells become open U-channel bodies plus flat side plates, with no accents and no supports.

Built by `source/fusion/lite.py` (Fusion, run with `lib.py` prepended, like the other part scripts). Model:
`3d/ULNA_concept2_lite.f3d` / `.step`. STLs here are already in print orientation (`source/printprep_lite.py`).

## Print time (Bambu Studio estimate, X1 Carbon, all 12 parts on one plate, no supports)

| File | Nozzle | Settings | Time | Filament |
|---|---|---|---|---|
| `ULNA_Lite_X1C_0.6_PLA.3mf` | 0.6 mm | 0.42 mm Standard, 2 walls, 5 % gyroid, 2 top/bottom | **2 h 07 min** | 110 g |
| `ULNA_Lite_X1C_0.4_PLA.3mf` | 0.4 mm | 0.28 mm Extra Draft, 2 walls, 5 % gyroid, 2 top/bottom | **2 h 25 min** | 95 g |

The printer's start-up routine (bed levelling, heating) comes on top. With the 0.4 nozzle, 0.32 mm layers gave about
2 h 20 min, but that is above the X1C profile's 0.28 mm limit, so it isn't used here.
PETG HF instead of PLA adds about 5–10 min. For comparison, rev B takes 11.3 h, or 9.7 h even with these minimal settings.

## Two printers at once

Two STLs, each holding half the parts already laid out for printing (each fits a 180 × 180 mm bed).
Built by `source/split_plates_lite.py`. Same settings as above, PLA:

| File | Parts | 0.4 nozzle | 0.6 nozzle |
|---|---|---|---|
| `ULNA_Lite_printer1_base_upperarm.stl` | L1 base, L3 body + 2 plates | 60 min, 38 g (with 5 mm brim) | — |
| `ULNA_Lite_printer2_turret_forearm.stl` | L2 turret, L4 body + 2 plates | 59 min, 37 g (with 5 mm brim) | — |

Ready-sliced Bambu files (X1C, 0.4 nozzle, Textured PEI, 5 mm brim): `ULNA_Lite_printer1_base_upperarm_X1C_0.4_PLA_brim.3mf`
and `ULNA_Lite_printer2_turret_forearm_X1C_0.4_PLA_brim.3mf`.

The two-printer set is a **4-servo build**: it leaves out the L5 wrist (the J5 servo) and the L6 gripper, so the arm ends at
the J4 servo horn. The single-plate 3mfs above and the individual STLs still include them if you want them later.

If the slicer asks whether to load the file as one object with several parts, choose yes. Don't let it auto-arrange,
or it may rotate the parts out of their print orientation.

**Bed adhesion:** the 115 mm link plates can lift at their ends and the turret stands 36 mm tall on ~8 cm². Print both
with a 5 mm outer brim (the 3mfs above), or turn on Brim (outer, 5 mm) in your own slicer.
Also wash the plate with dish soap and water (fingerprints are the usual cause), make sure the plate type selected in the
slicer matches the plate on the printer, and use glue stick on a smooth/cool plate.

## Parts (12, one colour)

| Part | Prints | Replaces |
|---|---|---|
| L1 base | servo sleeve up, 4 spokes with M6 holes flat | P1 |
| L2 turret | turntable down, open-top cradle | P2 |
| L3 body / L4 body | on its back, channel open upwards | P3 / P4 shell |
| L3 / L4 / L5 plate horn side + idle side | flat, inner face (servo side) down | P3 / P4 / P5 clevis cheeks |
| L5 wrist body | floor down | P5 cartridge |
| L6 end effector | flange down (rev B P6, jaws simplified) | P6 |

## Assembly differences from rev B

- Each link is **body + 2 side plates**. The plates take the place of the fork cheeks: the horn-side plate has the 4-hole
  pattern (PCD 14) plus a centre hole and bolts to the parent servo's horn; the idle-side plate has 1 hole for the idle hub screw.
- Each plate is fixed to its body with **2 × M3 × 10 pan-head screws** (L5: M3 × 8) into Ø2.5 mm pilot holes, which the screws thread themselves.
- The plates are 2.4 mm thick with no counterbores, so use pan/button heads. Horn screws can be the same as rev B or 1 mm shorter.
- Servos slide into the bodies from the open side (as rev B), with the spline and hub passing along the slots.

## Not checked yet

- **Nothing has been printed.** Print one L3 body and one plate pair first and test-fit a servo and the horn screws.
- Each joint was clash-checked alone over its full range in Fusion (no clashes). Combined poses were not checked, as in rev B.
- The plate-to-body joint (2 screws, 9 mm apart) is the weakest point. If a link wobbles there, add a drop of CA glue.
- PLA softens at about 55 °C. A stalled servo can get that hot, so don't leave the arm stalled under power (or print in PETG HF).
- The base holds J1 in an 18 mm-deep friction sleeve and is light: bolt or clamp the spokes to the bench before running it.
