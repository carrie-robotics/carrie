# Drive wheel hub I

The drive wheel hub for the RobStride 02 actuator and the 6.5 in hoverboard tire. It is a two-plate tire clamp: a flat plate outboard, a printed ring that carries the tire, and a flat ring inboard, held together by six long flat-head screws. The tire seat is 114 mm, set from seat test hoops on 2026-11-15.

A PLA print of hub I carried a 221 lb rider on 2026-12-12. The PPA-CF print below is the next one.

![hub I](render-I.png)

## Files

| File | What it is |
| --- | --- |
| `hub-I-x1c-sliced.3mf` | Plate 1, sliced: ring, 122 mm clamp plate and 14.3 mm boss spacer. 6.6 h, 186 g. |
| `hub-I-inboard-x1c-sliced.3mf` | Plate 2, sliced: the 122 mm inboard flat ring with six countersinks. 1.1 h, 29 g. |
| `hub-I-project.3mf`, `hub-I-inboard-project.3mf` | The same two plates unsliced, to change filament, plate type or a setting. |
| `hub-I-ring.step` / `-print.stl` | Printed ring: 114 mm seat, 82.5 mm bore, 37 mm tall, six 4.3 mm bolt passages on a 100 mm circle. |
| `plate-I-clamp.step` / `-print.stl` | Outboard flat plate, 122 mm, 6.35 mm thick. |
| `ring-I-inboard.step` / `-print.stl` | Inboard flat ring, 122 mm, 82.5 mm bore, 6.35 mm thick, six countersinks. |
| `spacer-14.3.step` / `-print.stl` | Boss spacer, 36 mm, 14.3 mm thick, between the output boss and the plate. |
| `render-I.png` | Picture of the assembled hub. |
| `geometry.json` | Numbers from the CAD script. It also lists the superseded samples F, G and H, which are not in this folder. |

STEP files are solids in print orientation. STL files are already turned the way they print, z = 0 on the bed.

## Printing

Sliced 2026-12-13 for the settings these parts are printed with.

- Printer: Bambu Lab X1 Carbon, 0.6 mm hardened steel nozzle, Textured PEI plate. Printer preset `Bambu Lab X1 Carbon 0.6 nozzle`.
- Filament: PPA-CF, preset `Bambu PPA-CF @BBL X1C 0.6 nozzle` (290 C nozzle, 100 C bed).
- Process: `0.30mm Standard @BBL X1C 0.6 nozzle`, 0.30 mm layers, 4 walls, 25 % gyroid infill, no brim, no supports.
- Holes print a little small: run a 4.3 mm drill through the M4 holes and a 4 mm drill through the three plain holes.
- Time and material are the slicer's estimates (Bambu Studio 2.07).

## Hardware

See the [assembly guide](../../../docs/build/assembly.md). In short: six M4 x 25 socket cap screws through plate and spacer into the actuator output, and six M4 x 55 flat-head screws (ISO 10642) from the inboard ring through the printed ring to M4 nuts on washers at the plate.

The scripts that generate and slice these files are not in the repo yet; they depend on tooling outside it.
