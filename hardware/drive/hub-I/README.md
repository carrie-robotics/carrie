# Drive wheel hub I

The drive wheel hub for the RobStride 02 actuator and the 6.5 in hoverboard tire. It is a two-plate tire clamp: a flat plate outboard, a printed ring that carries the tire, and a flat ring inboard, held together by six long flat-head screws. The tire seat is 114 mm, set from seat test hoops on 2026-11-15, and both plates were re-sliced that day.

A PLA print of hub I carried a 221 lb rider on 2026-12-12. The PPA-CF print below is the next one.

![hub I](render-I.png)

## Files

| File | What it is |
| --- | --- |
| `hub-I-x1c-sliced.3mf` | Plate 1, sliced: ring, 122 mm clamp plate and 14.3 mm boss spacer. 9.0 h, 236 g. |
| `hub-I-inboard-x1c-sliced.3mf` | Plate 2, sliced: the 122 mm inboard flat ring with six countersinks. 1.7 h, 45 g. |
| `hub-I-project.3mf`, `hub-I-inboard-project.3mf` | The same two plates unsliced, to change filament, plate type or a setting. |
| `hub-I-ring.step` / `-print.stl` | Printed ring: 114 mm seat, 82.5 mm bore, 37 mm tall, six 4.3 mm bolt passages on a 100 mm circle. |
| `plate-I-clamp.step` / `-print.stl` | Outboard flat plate, 122 mm, 6.35 mm thick. |
| `ring-I-inboard.step` / `-print.stl` | Inboard flat ring, 122 mm, 82.5 mm bore, 6.35 mm thick, six countersinks. |
| `spacer-14.3.step` / `-print.stl` | Boss spacer, 36 mm, 14.3 mm thick, between the output boss and the plate. |
| `render-I.png` | Picture of the assembled hub. |
| `geometry.json` | Numbers from the CAD script. It also lists the superseded samples F, G and H, which are not in this folder. |

STEP files are solids in print orientation. STL files are already turned the way they print, z = 0 on the bed.

## Printing

- Printer: Bambu Lab X1 Carbon, hardened steel nozzle (0.4 mm in these slices, 0.6 mm as printed), Textured PEI plate.
- Filament: PPA-CF, Bambu Studio preset `Bambu PPA-CF @BBL X1C`. Process `0.20mm Standard @BBL X1C`, 4 walls, 100 % infill, no supports, no brim.
- Time and material are the slicer's estimates for these 0.4 mm slices (Bambu Studio 2.07).
- Holes print a little small: run a 4.3 mm drill through the M4 holes and a 4 mm drill through the three plain holes.

## As printed

The sliced `.3mf` files here are sliced for a 0.4 mm nozzle, 0.20 mm layers, 4 walls, 100 % zig-zag infill. That is not how the parts are printed. On 2026-12-13 the builder wrote: "btw i am printing them with 4 permiters, gyroid infill at 25% with a 0.6 nozzle (because ppa-cf)". So the as-printed settings are a 0.6 mm nozzle, 4 walls and 25 % gyroid infill. The times and grams in this README are for the 0.4 mm slices, not the as-printed settings. To print from these files, open the `-project.3mf`, change the nozzle, walls and infill, and slice again.

## Hardware

See `docs/drive-corner-fasteners.md`. In short: six M4 x 25 socket cap screws through plate and spacer into the actuator output, and six M4 x 55 flat-head screws (ISO 10642) from the inboard ring through the printed ring to M4 nuts on washers at the plate.

The scripts that generate and slice these files are not in the repo yet; they depend on tooling outside it.
