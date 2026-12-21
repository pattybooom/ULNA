# ULNA Compact · 298 mm
Four-axis STS3215 arm. The files in this pack are in millimetres and already oriented with their chosen bed faces down. Import each STL as a separate part at 100%. Print three copies of part 03 and one of every other STL. Part 05 contains the separate logo letters.

For a retrofit of the original 453 mm four-axis ULNA, reprint 07, 09, 10, 11, 12 and 13. Reuse the base, turntable, shoulder cover and wrist parts. The compact upper arm uses two core screws on each side.

Joint axes above the bench in the straight pose are 110 mm at the shoulder, 172 mm at the elbow and 254 mm at the wrist. The tool mounting face is 298 mm high. Fully extended horizontally, the shoulder-to-flange distance is 188 mm.

## Motion checks

Printed-part surface checks found no crossing in the upright pose, at a 90° shoulder angle with elbow and wrist straight, or at shoulder/elbow/wrist angles of 35°/55°/−30°. The old 50°/100°/30° pose hits the base. In individual 5° sweeps from upright, the first observed collisions were at ±105° shoulder, ±105° elbow and ±100° wrist. Combined poses depend on all three angles. Bench speed, cable travel and load capacity still need physical testing.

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

## Assembly notes

- No soldering, no heat-set inserts. Drive every M3 × 10 slowly with the 2 mm hex bit; the first
  time cuts the thread.
- Glue (CA) only: corner caps, corner trim, logo inlay. Everything else is screwed so it can come apart.
- Fit the 4 turntable-to-horn screws **before** the column goes on — the column covers them.
- Give each servo its own ID (base 1, shoulder 2, elbow 3, wrist 4) one at a time, before chaining them.
