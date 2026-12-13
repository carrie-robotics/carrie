# Boreas motor mounts, left and right

The mounts that hold each RobStride 02 drive motor to the Boreas base plate. This is the final version of 2026-11-19: wheel plane B (the wheel 12 mm further in), cable exit C, 5 mm top chamfers, 8 mm screw channels, and a 5 mm x 45 degree trim on the tub-side upright edge of each tower end. The right mount is the left one's mirror image.

| Left | Right |
| --- | --- |
| ![left](render-motor-mount-left.png) | ![right](render-motor-mount-right.png) |

## Files

| File | What it is |
| --- | --- |
| `mount-left-x1c-sliced.3mf` | Left mount, sliced. 5.9 h, 142 g. |
| `mount-right-x1c-sliced.3mf` | Right mount, sliced. 5.9 h, 142 g. |
| `mount-left-project.3mf`, `mount-right-project.3mf` | The same plates unsliced, to change filament, plate type or a setting. |
| `motor-mount-left.step`, `motor-mount-right.step` | Each mount as a solid. |
| `motor-mount-left-print.stl`, `motor-mount-right-print.stl` | Each mount as a mesh, turned the way it prints (160 x 80 x 32.4 mm). |
| `render-motor-mount-left.png`, `render-motor-mount-right.png` | Pictures of each mount. |
| `geometry.json` | Numbers from the CAD script. |
| `slice-verification.json` | Results of the checks on the sliced G-code. It also covers two test coupon plates that are not in this folder. |

## Printing

- Printer: Bambu Lab X1 Carbon, hardened steel nozzle (0.4 mm in these slices, 0.6 mm as printed), Textured PEI plate.
- Filament: PPA-CF, Bambu Studio preset `Bambu PPA-CF @BBL X1C`. Process `0.20mm Standard @BBL X1C`, 5 walls, 40 % gyroid infill, 5 mm outer brim (trim it off), no supports.
- The mount lies with its panel's outer face on the bed. Every bore that lies flat has a 45 degree roof, so nothing prints over air.
- Time and material are the slicer's estimates for these 0.4 mm slices.

## As printed

The sliced `.3mf` files here are sliced for a 0.4 mm nozzle, 0.20 mm layers, 5 walls, 40 % gyroid infill. That is not how the parts are printed. On 2026-12-13 the builder wrote: "btw i am printing them with 4 permiters, gyroid infill at 25% with a 0.6 nozzle (because ppa-cf)". So the as-printed settings are a 0.6 mm nozzle, 4 walls and 25 % gyroid infill. The times and grams in this README are for the 0.4 mm slices, not the as-printed settings. To print from these files, open the `-project.3mf`, change the nozzle, walls and infill, and slice again.

## Hardware

See `docs/drive-corner-fasteners.md` for the screws and inserts each mount takes: the motor's M3 screws, and the M6 inserts in the towers for the screws from the base plate.

The scripts that generate and slice these files are not in the repo yet; they depend on tooling outside it.
