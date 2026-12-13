---
slug: /base
---

# Base and electronics

Carrie reuses the Boreas tub, aluminium top plate and two rear swivel casters.
A motor at each front wheel provides differential drive. When the wheels turn
at equal speeds in opposite directions, the base pivots about the midpoint of
the drive axle. The [fixed spine](spine.md) stands over that point.

## Chassis geometry

The top plate is the reference for locating parts. A row of holes marks the
drive axle. The casters share a beam that rocks freely about a central pivot,
so one caster can rise over a bump while the other stays down. The prototype
keeps this motion and adds no stops.

| Boreas measurement | Distance |
| --- | ---: |
| Plate width at widest point | 390 mm |
| Width between wheel cutouts | 350 mm |
| Plate thickness | about 10 mm |
| Floor to top of plate | 130 mm |
| Drive axle to nose | 135 mm |
| Drive axle to rear caster axes | 325 mm |
| Spacing between caster axes | 285 mm |
| Inside of tub, length × width × depth | 385 × 335 × 80 mm |

The wheels extend beyond the plate. With the [plane B mounts](drive.md),
the width across the outer wheel nuts is **475 mm (est.)**. Check the full
swept width with the arm tucked and the casters turned before testing doorways.

## Battery placement

The battery selected for the prototype is a 48 V, 13 Ah (624 Wh) UPP S039-3
pack. It stays on the deck within the outline of the base. Two layouts remain
open.

- **X, across the back.** The pack sits just ahead of the caster notches.
  This places its mass behind the axle and keeps it centred left to right.
  The [stability estimates](stability.md) use this layout.
- **L, along one side.** This frees a longer strip of deck on the other side.
  The pack needs clearance above the rising caster fastener as the beam rocks.
  The side and support height are undecided.

The powered floor tests used a 48 V bench supply. Battery operation, power
distribution and the final cable routing still need integration.

## Onboard systems

The Qualcomm IQ-9075 evaluation kit is the planned onboard computer for
perception, navigation and manipulation. A Livox Mid-360 lidar will provide
localization data and help detect obstacles. The front camera on the post
will look down at the workspace. The exact lidar position, computer shelf
and camera bracket are open.

The layout leaves space near the axle for future torso yaw and lift. The
intent is to keep the yaw mechanism inside the tub, clear of the wheel area
and ground. Neither mechanism is part of the first build.
