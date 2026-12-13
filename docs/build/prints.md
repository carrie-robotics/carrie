---
sidebar_label: Prints
description: Every 3D-printed part on Carrie with material, slicer settings, print time, mass, status and links to the files.
---

# Printed parts

Five sliced files cover Carrie's structural parts. Two more are PLA test
prints. All seven are sliced for one printer and one set of settings.

## Settings

| Setting | Value |
| --- | --- |
| Printer | Bambu Lab X1 Carbon, 0.6 mm hardened steel nozzle, Textured PEI plate |
| Process | `0.30mm Standard @BBL X1C 0.6 nozzle`. 0.30 mm layers, 4 walls, 25% gyroid infill, no supports |
| Structural parts | PPA-CF, preset `Bambu PPA-CF @BBL X1C 0.6 nozzle`. 290 °C nozzle, 100 °C bed. Dry the filament first |
| Test prints | PLA, preset `Bambu PLA Basic @BBL X1C 0.6 nozzle`. 220 °C nozzle, 55 °C bed |

Times and masses are the slicer's estimates from Bambu Studio. Each sliced
file was read back and checked for these settings, the printer's own start
and end routines and the absence of support paths.

## Parts

Status as of 13 December 2026.

| Part | Material | Time | Mass | Per robot | Status | Files |
| --- | --- | ---: | ---: | ---: | --- | --- |
| Hub I plate 1. Printed ring, outboard clamp plate and 14.3 mm spacer | PPA-CF | 6.6 h | 186 g | 2 | Not yet printed in PPA-CF. A PLA print is in use on the left wheel | [hub-I](https://github.com/carrie-robotics/carrie/tree/main/hardware/drive/hub-I), `hub-I-x1c-sliced.3mf` |
| Hub I plate 2. Inboard ring with six countersinks | PPA-CF | 1.1 h | 29 g | 2 | Not yet printed in PPA-CF. A PLA print is in use on the left wheel | [hub-I](https://github.com/carrie-robotics/carrie/tree/main/hardware/drive/hub-I), `hub-I-inboard-x1c-sliced.3mf` |
| Motor mount, left | PPA-CF | 4.4 h | 127 g | 1 | Printed and in use | [boreas-mount](https://github.com/carrie-robotics/carrie/tree/main/hardware/drive/boreas-mount), `mount-left-x1c-sliced.3mf` |
| Motor mount, right | PPA-CF | 4.4 h | 127 g | 1 | Not yet printed | [boreas-mount](https://github.com/carrie-robotics/carrie/tree/main/hardware/drive/boreas-mount), `mount-right-x1c-sliced.3mf` |
| Spine foot | PPA-CF | 12.5 h | 381 g | 1 | Not yet printed | [spine/foot](https://github.com/carrie-robotics/carrie/tree/main/hardware/spine/foot), `spine-foot-x1c-sliced.3mf` |
| Spine foot hole template, test | PLA | 0.9 h | 53 g | 1 | Not yet printed | [spine/foot/tests](https://github.com/carrie-robotics/carrie/tree/main/hardware/spine/foot/tests), `hole-template-x1c-sliced.3mf` |
| Spine foot socket ring, test | PLA | 0.7 h | 38 g | 1 | Not yet printed. It needs the post to try it on | [spine/foot/tests](https://github.com/carrie-robotics/carrie/tree/main/hardware/spine/foot/tests), `socket-ring-x1c-sliced.3mf` |

One robot takes about 1065 g of PPA-CF and 36.7 hours of printing for the
structural parts. The two PLA tests add 91 g and 1.6 hours.

Each folder also holds the unsliced project file, a STEP solid and an STL
turned the way it prints. A wheel needs one of each hub plate.

## Notes for each part

**Hub I.** No brim. Holes print a little small. Run a 4.3 mm drill through
the M4 holes and a 4 mm drill through the three plain holes. The PLA hub
rolled a total of about 129 kg in the [left drive test](../design/drive.md) on
12 December 2026.

**Motor mounts.** The mount lies with its panel's outer face on the bed and
has a 5 mm outer brim to trim off. Every bore that lies flat has a 45 degree
roof, so nothing prints over air. The right mount mirrors the left. The left
mount on the robot was printed in PPA-CF before these files were sliced again
on 13 December 2026. The record does not say whether that print includes the
last change, a 5 mm trim on the tower corners.

**Spine foot.** It prints flange down, as it is used. The ribs rise at
67 degrees and the screw holes bridge themselves. The slice adds a 5 mm brim
to hold the flange's corners down. The foot is a prototype and waits on the
two PLA tests.

**PLA tests.** Both are cut from the foot's own dimensions and use the foot's
process settings, so a fit found in PLA carries over. The last tenths of a
millimetre can differ in PPA-CF. No brim. The
[assembly guide](assembly.md#pla-checks-first) says what to check with each.

## Not here yet

The shoulder plate, its 45 degree wedge and the camera bracket are not
designed. The scripts that generate and slice these files depend on tooling
outside the repository.
