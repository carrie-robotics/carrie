---
id: overview
slug: /
sidebar_label: Overview
description: The Boreas mobile base, fixed spine and single-arm prototype for indoor pick and carry tasks.
---

# Carrie mobile manipulator

Carrie is an indoor robot designed to pick up objects, carry them between rooms
and put them down. The first task is a table-to-table delivery. Carrie will pick
up a block of known size from a marked spot, set it on a tray on the robot,
tuck the arm for travel and deliver the block to a second table.

![Concept seen from the right. A fixed post over the drive axle carries a front camera and a hanging arm. Two rear casters support the deck.](layout.svg)

## Prototype status · 13 December 2026

The **left drive has moved the base** under load. The right motor is on order.
The fixed spine and arm are still at the design stage. The first complete robot
will use one right arm, with room for a second arm later.

| Part | Current design |
| --- | --- |
| [Base and electronics](base.md) | Boreas chassis, two front drive wheels and a free rear rocker |
| [Drive and test results](drive.md) | RobStride RS02 motors inside removable hub I wheels |
| [Spine and arm](spine.md) | Fixed 1500 mm post, printed foot and a reBot Arm B601-RS on a 45° wedge |
| [Mass and stability](stability.md) | 34.2 kg with one arm on bench power (est.). Full forward reach can tip the robot. |

To build what exists so far, see the [assembly guide](../build/assembly.md),
the [printed parts](../build/prints.md) and the
[bill of materials](../build/bom.md).

The longer-term goals include handling varied objects and folding laundry.
The base needs to fit through doorways and cross rugs and thresholds. Stairs
are outside the design scope. The [decision log](decisions.md) explains which
choices keep the first build small.

## Open questions

- **Drive.** How does the base track and turn with both motors powered? Check
  wheel direction, bearing loads, clearance and durability with the PPA-CF hubs.
- **Power and sensing.** Where will the battery, lidar and computer fit without
  blocking the rocker, the arm or access to the motor cables?
- **Arm.** Does the measured mounting pattern match the proposed shoulder plate?
  Can the arm reach both the table and the tray? In the last clearance model,
  the arm extended 60 mm ahead of the nose in both the hanging and folded
  poses, outside the base footprint. Neither pose has been rechecked with
  the current fixed spine.
- **Limits.** How far can the arm extend under load? Weigh the assembled base
  and measure the load on the rear casters before setting software limits on
  reach and braking.
