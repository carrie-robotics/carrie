# Boreas motor mounts, left and right

The mounts that hold each RobStride 02 drive motor to the Boreas base plate. This is the final version of 2026-11-19: wheel plane B (the wheel 12 mm further in), cable exit C, 5 mm top chamfers, 8 mm screw channels, and a 5 mm x 45 degree trim on the tub-side upright edge of each tower end. The right mount is the left one's mirror image.

| Left | Right |
| --- | --- |
| ![left](render-motor-mount-left.png) | ![right](render-motor-mount-right.png) |

## Files

| File | What it is |
| --- | --- |
| `mount-left-x1c-sliced.3mf` | Left mount, sliced. 4.4 h, 127 g. |
| `mount-right-x1c-sliced.3mf` | Right mount, sliced. 4.4 h, 127 g. |
| `mount-left-project.3mf`, `mount-right-project.3mf` | The same plates unsliced, to change filament, plate type or a setting. |
| `motor-mount-left.step`, `motor-mount-right.step` | Each mount as a solid. |
| `motor-mount-left-print.stl`, `motor-mount-right-print.stl` | Each mount as a mesh, turned the way it prints (160 x 80 x 32.4 mm). |
| `render-motor-mount-left.png`, `render-motor-mount-right.png` | Pictures of each mount. |
| `geometry.json` | Numbers from the CAD script. |
| `slice-verification.json` | Results of the checks on the sliced G-code: presets, nozzle, layer height, walls, infill, PPA-CF temperatures, official start and end G-code present, no support paths, no slicer warnings. |

## Printing

Sliced 2026-12-13 for the settings these parts are printed with.

- Printer: Bambu Lab X1 Carbon, 0.6 mm hardened steel nozzle, Textured PEI plate. Printer preset `Bambu Lab X1 Carbon 0.6 nozzle`.
- Filament: PPA-CF, preset `Bambu PPA-CF @BBL X1C 0.6 nozzle` (290 C nozzle, 100 C bed).
- Process: `0.30mm Standard @BBL X1C 0.6 nozzle`, 0.30 mm layers, 4 walls, 25 % gyroid infill, 5 mm outer brim (trim it off), no supports.
- The mount lies with its panel's outer face on the bed. Every bore that lies flat has a 45 degree roof, so nothing prints over air.
- Time and material are the slicer's estimates (Bambu Studio 2.07).

## Hardware

See the [assembly guide](../../../docs/build/assembly.md) for the screws and inserts each mount takes: the motor's M3 screws, and the M6 inserts in the towers for the screws from the base plate.

The scripts that generate and slice these files are not in the repo yet; they depend on tooling outside it.
