# Spine foot

The printed PPA-CF foot for Carrie's fixed spine. One part holds the 40 x 80 mm post on the middle of the drive axle. It bolts through the Boreas top plate's four existing M6 tapped holes, 62.5 mm apart fore and aft and 105 mm across. The post passes through the socket and stands on the plate.

This is a prototype. It has not been printed or test-fitted. Print the two PLA tests in `tests/` first.

![spine foot](render-spine-foot.png)

## Files

| File | What it is |
| --- | --- |
| `spine-foot-x1c-sliced.3mf` | The foot, sliced. 12.5 h, 381 g. |
| `spine-foot-project.3mf` | The same plate unsliced, to change filament, plate type or a setting. |
| `spine-foot.step` / `-print.stl` | The foot as a solid and as a mesh, lying as it prints, flange down (180 x 150 x 110 mm). |
| `render-spine-foot.png` | Picture of the foot. |
| `geometry.json` | Numbers from the CAD script: every parameter, the part's size and the design checks. |
| `slice-verification.json` | Results of the checks on the sliced G-code: presets, nozzle, layer height, walls, infill, PPA-CF temperatures, official start and end G-code present, no support paths, size and height as modelled. |

## Printing

- Printer: Bambu Lab X1 Carbon, 0.6 mm hardened steel nozzle, Textured PEI plate. Printer preset `Bambu Lab X1 Carbon 0.6 nozzle`.
- Filament: PPA-CF, preset `Bambu PPA-CF @BBL X1C 0.6 nozzle` (290 C nozzle, 100 C bed). Dry it first.
- Process: `0.30mm Standard @BBL X1C 0.6 nozzle`, 0.30 mm layers, 4 walls, 25 % gyroid infill, 5 mm brim (trim it off), no supports.
- The foot prints flange down, as it is used. The ribs rise at 67 degrees and the screw holes bridge themselves.
- Time and material are the slicer's estimates.

## The post

A generic metric 40 x 80 mm T-slot bar with 8 mm slots, 1500 mm long. By the seller's dimension drawing it has 4.5 mm corner radii, two 8.2 mm slots 40 mm apart on each 80 mm face and one on each 40 mm face. The socket is 80.5 x 40.5 mm inside with twelve screw holes at those slots. The drawing is nominal. If the bar measures more than 80.3 x 40.3 mm, the socket needs to grow and the foot needs a new slice.

## PLA test prints: `tests/`

Both parts are cut from the foot's own dimensions. They use the same printer and process presets with `Bambu PLA Basic @BBL X1C 0.6 nozzle`, no brim and no supports. Neither has been printed.

| Hole template | Socket ring |
| --- | --- |
| ![hole template](tests/render-hole-template.png) | ![socket ring](tests/render-socket-ring.png) |

| File | What it is |
| --- | --- |
| `tests/hole-template-x1c-sliced.3mf` | The flange outline, 1.8 mm thick, with the four M6 holes, four sight notches and a window where the post stands. 0.9 h, 53 g. |
| `tests/socket-ring-x1c-sliced.3mf` | A 20 mm slice of the socket with one row of six screw holes. It tries the bar, its slots, the T-nuts and the M8 x 20 screws. 0.7 h, 38 g. |
| `tests/*-project.3mf`, `*.step`, `*-print.stl` | The unsliced plates and the models. |
| `tests/geometry.json`, `tests/slice-verification-*.json` | The parts' sizes and the checks on each sliced G-code. |

## Hardware

See the [assembly guide](../../../docs/build/assembly.md#spine-foot). In short: four M6 x 20 socket cap screws with 12 mm washers into the top plate, and twelve M8 x 20 socket cap screws with washers into M8 spring-ball T-nuts in the post's slots.

The scripts that generate and slice these files are not in the repo yet; they depend on tooling outside it.
