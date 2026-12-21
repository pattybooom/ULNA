# ULNA print guide

These 17 STL files are for the original 453 mm ULNA. The current
`../ulna_build.py` generates the 298 mm compact revision in a new Fusion document.
For a compact retrofit, use the compact model for parts 07 and 09–13.
The original base, turntable, shoulder cover and wrist parts fit both revisions.
File names start with the colour. Rotate each part in your slicer as listed below; the files
are in "arm standing straight up" orientation, not print orientation.

## Settings (ABS)

- Enclosed printer, bed ~100 °C, brim on the big parts (base housing, bottom plate, column, forearm)
- 0.2 mm layers
- **4 walls / perimeters** — the M3 screws cut their threads into the plastic, walls give them grip
- 30–40 % gyroid infill
- Supports: **build plate only**, only where listed

## Parts

| # | Part | Colour | Qty | Print with this face on the bed | Supports |
|---|------|--------|-----|----------------------------------|----------|
| 01 | Base Housing | black | 1 | Open bottom down (as modelled) | Yes, under the top plate (tree supports) and the rear cable hole |
| 02 | Base Bottom Plate | black | 1 | Flat plate down (as modelled) | No |
| 03 | Base Corner Cap | white | **3** | Back (glue) face down — use "lay on face" | No |
| 04 | Base Corner Trim | white | 1 | Top face down (upside down) | No |
| 05 | Base Logo Inlay | white | 1 | Letter face down | No |
| 06 | Turntable | white | 1 | Top face down (boss pointing up) | No |
| 07 | Shoulder Column | black | 1 | Bottom down (as modelled) | Small ones for the side holes if your printer struggles with bridges |
| 08 | Shoulder Cover | white | 1 | Inside face (ribs) down, pin pointing up | Yes, fills the 1.5 mm gap beside the ribs |
| 09 | Upper Arm Plate (Horn Side) | white | 1 | Outside face down (raised pads pointing up) | No |
| 10 | Upper Arm Plate (Idler Side) | white | 1 | Outside face down | No |
| 11 | Upper Arm Core | black | 1 | End down, standing up (as modelled) | No |
| 12 | Forearm Body | black | 1 | Closed side down, servo pockets open upwards | No |
| 13 | Forearm Cover | white | 1 | Inside face (ribs) down, pins pointing up | Yes, as 08 |
| 14 | Wrist Plate (Horn Side) | white | 1 | Outside face down (pad pointing up) | No |
| 15 | Wrist Plate (Idler Side) | white | 1 | Outside face down | No |
| 16 | Wrist Bridge | black | 1 | Flat down (as modelled) | No |
| 17 | Tool Flange | white | 1 | Flat bottom down (socket pointing up) | No |

Rough filament use: ~400 g black, ~150 g white.

## Print order

1. **Test fit first:** 16 Wrist Bridge, 17 Tool Flange, 15 Wrist Plate (Idler Side) and 08 Shoulder Cover.
   Check an M3 × 10 screws in firmly, and the cover's 8 mm pin turns freely in the plate's hole.
   Too tight or loose → change `TOL` / `RUN` at the top of `ulna_build.py`, rebuild, re-export.
2. The arm: 07, 09–15.
3. The base: 01, 03–06.
4. **02 Base Bottom Plate last**, after the Bus Servo Adapter arrives — check its holes really are
   37 × 28 mm (the board pegs and clamps are built around that).

## Assembly notes

- No soldering, no heat-set inserts. Drive every M3 × 10 slowly with the 2 mm hex bit; the first
  time cuts the thread.
- Glue (CA) only: corner caps, corner trim, logo inlay. Everything else is screwed so it can come apart.
- Fit the 4 turntable-to-horn screws **before** the column goes on — the column covers them.
- Give each servo its own ID (base 1, shoulder 2, elbow 3, wrist 4) one at a time, before chaining them.
