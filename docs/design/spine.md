---
slug: /spine
---

# Spine and arm

**Option A** centres a fixed post on the drive axle. The post stands directly
on the Boreas top plate inside a printed PPA-CF foot. The arm height can be
adjusted by hand during setup. There is no powered lift or torso yaw in this
prototype.

## Post and foot

The post is an uncut **1500 mm metric 40 × 80 mm T-slot extrusion**, with
the 80 mm dimension running front to back. The 130 mm deck height puts the
top at about 1630 mm above the floor.

The foot uses the plate's four existing M6 tapped holes on a **105 mm across
× 62.5 mm fore–aft** rectangle. The pattern appears centred on the axle to
within a few millimetres (est.). No new holes are planned.

| Interface | Proposed fit |
| --- | --- |
| Foot to deck | Four M6 × 20 screws through a 180 × 150 × 10 mm flange |
| Foot to post | Ribbed 110 mm tall socket with 8 mm walls and an 80.5 × 40.5 mm opening |
| Post fasteners | Up to twelve M8 × 20 screws into spring-ball T-nuts for 40 series, 8 mm slots |

The slot opening is nominally 8.2 mm. The actual profile, slot lip, T-nut fit
and bar mass still need measurement. Two PLA checks come before the PPA-CF
foot. A thin flange template checks the four holes and the axle alignment.
A short socket ring checks the post fit and screw engagement.
The [assembly guide](../build/assembly.md#spine-foot) has the steps and the
[prints page](../build/prints.md) links the files.

## Right shoulder

The first arm is a **reBot Arm B601-RS** with six joints and a gripper.
Its nominal specifications are 754 mm reach, 2.5 kg payload and about 6.7 kg
arm mass. The [whole robot's tipping margin](stability.md) limits what it can
carry at a given reach.

A flat shoulder plate will sit on a printed **45° wedge** on the right side of
the post. The face points halfway between forward and right to improve
cross-body reach. With the arm's local X axis pointing down, the arm can
hang at rest without continuous holding torque. The left side stays free for a future arm.

**The plate and wedge are the next parts to design.** The proposed interface
uses the arm's four M4 screws on a 68 mm square. Confirm the pattern and
screw-head recess depth on the arm before finalizing the plate. T-nuts will
let the wedge slide along the post when loosened.

## Heights above the floor

| Feature | Target (est.) |
| --- | ---: |
| Carry tray, placeholder | 800 mm |
| Shoulder joint | 1230 mm |
| Shoulder plate centre | 1250 mm |
| Manual shoulder adjustment range | 980–1380 mm |
| Front camera | 1520 mm |

The camera mounts on the front face, leaving about 110 mm of post above it
for a possible articulated head. The camera bracket and tray layout are
pending. Check the full arm motion against the wheel, deck, camera and tray,
including the folded travel pose.
