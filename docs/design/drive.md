# Drive and test results

Each front wheel turns directly on a RobStride RS02 output rated for
6 N·m continuous torque and 17 N·m peak. The actuator body
stays fixed to the base while the tire rotates around it. The output bearing
carries the wheel load without an extra support bearing.

## Hub I

![Exploded hub showing the tire, printed seat and two clamping faces](../images/drive-corner-fasteners/hub-clamp.png)

Six long M4 screws pull a flat inboard ring and an outboard plate together
around a solid 6.5 inch hoverboard tire. Loosening the clamp releases the tire
without cutting a bond or replacing the printed seat.

- **Tire.** The measured outer diameter was roughly 157–160 mm. The model uses
  158.5 mm (est.). The tire is 46.5 mm wide at its widest point.
- **Seat.** A 114 mm test hoop gave a light press fit. The printed ring is
  37 mm long, so the two 122 mm clamping faces squeeze the 37.5 mm tire lip
  while clearing its shoulders.
- **Motor.** The 82.5 mm bore leaves about 2 mm radial clearance (est.) around
  the motor. A 14.3 mm spacer separates the plate from the output boss.
  A second set of six M4 screws attaches the assembly to the output.

See the [hub I models and print files](https://github.com/carrie-robotics/carrie/tree/main/hardware/drive/hub-I)
and the [drive corner fasteners and assembly diagrams](https://github.com/carrie-robotics/carrie/blob/main/docs/drive-corner-fasteners.md).

## Boreas mounts

Mirrored PPA-CF mounts replace the original side blocks. Each mount takes six M3
motor screws, locates on the tub tab with a dowel and bolts to the two M5 posts
110 mm apart. Two M6 inserts tie the towers to the top plate.

**Plane B** moves each wheel 12 mm inboard relative to the first fit. The tire
cleared the uncut plate in a physical fit check. The final design includes 5 mm
chamfers at the top and on the tower corners by the bent sheet, plus 8 mm tool
access channels.

The [left and right mount files](https://github.com/carrie-robotics/carrie/tree/main/hardware/drive/boreas-mount)
use sideways cable exit C. The sockets face fore and aft, keeping both leads
below the plate. For service, the options are to disconnect at the
far end of the cable or redesign the mount with a removable motor plate.
The top screw and locating pin lengths also need confirmation.

## CAN assignments

The planned shared link is SocketCAN `can0` at 1 Mbit/s via a UTC-T01 adapter.
Only the left RS02 was connected during the test.

| Device | Decimal ID | Evidence |
| --- | ---: | --- |
| Left drive | 32 | Changed from 127 and verified after power cycling. Negative motor velocity drives the chassis forward. |
| Right drive | 33 | Reserved. Assignment and forward direction still need verification. |
| B601-RS joints and gripper | 1–7 | Expected from the arm software. A scan of the arm alone is pending. |

The [CAN ID plan](https://github.com/carrie-robotics/carrie/blob/main/docs/can-ids.md)
keeps IDs 1–31 clear of the drive. The [device registry](https://github.com/carrie-robotics/carrie/blob/main/config/can_devices.yaml)
still lists the left drive as planned. The bench test confirmed its assignment
on 12 December.

## Left drive smoke test · 12 December 2026

The 19.5 kg test base carried one powered **PLA hub I on a PPA-CF mount**, an
unpowered opposite wheel acting as a pivot, both casters and the 48 V supply.
The arm and battery were absent. The RS02 ran in velocity mode at 47.7–47.8 V.

| Test | Observed result |
| --- | --- |
| Wheel raised, 1 and 3 rad/s | Smooth in both directions. Current stayed below 0.7 A. |
| Bare base on floor, 3 rad/s | 1.2–1.5 A rolling, 1.8 A peak. Timed moves gave unequal travel. |
| 28.6 kg total, 0.30 m each way | Position feedback brought the wheel back within about 6 mm of its start. Peak current was 2.7 A. |
| About 94 kg total, 0.30 m each way | 10.2 A peak. Return error about 12 mm. |
| About 129 kg total | Stalled at 5 A and 10 A limits. Completed at 15 A. The 0.30 m run peaked at 15 A and overshot the 3.3 rad/s target, reaching 4.1 rad/s. Return error about 8 mm. |

No drive fault was reported, even during stalls. Return errors come from wheel
rotation, so they say little about chassis positioning. The heaviest starts
exceeded the motor's continuous current rating of 7 A. These short runs
establish no payload or endurance rating for Carrie.

The second motor has been ordered. The PPA-CF wheel print and two-wheel floor
test are pending. The RS02 output bearing's allowable moment is still unknown.
The planned 30 N·m static bending test and one-hour bump test remain open.
