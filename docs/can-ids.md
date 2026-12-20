# CAN ID plan

The list of devices lives in [`config/can_devices.yaml`](../config/can_devices.yaml).
This page explains the numbers in it.

Carrie's drive motors and the reBot arm share one CAN adapter (`can0`, 1 Mbit/s).
They are not on the bus together today, but they will be, so no Carrie device may
use an ID the arm uses.

## The plan

| IDs (decimal) | Hex | Owner | Notes |
| --- | --- | --- | --- |
| 0 | 0x00 | nobody | The RobStride SDK refuses to address ID 0. |
| 1 to 7 | 0x01 to 0x07 | reBot arm | Joints 1 to 6 and the gripper. Off limits. |
| 8 to 15 | 0x08 to 0x0F | reBot arm | Held for the arm. Off limits. |
| 16 to 31 | 0x10 to 0x1F | nobody | Guard band. The Damiao arm answers on 17 to 23. |
| 32 to 39 | 0x20 to 0x27 | Carrie drive | `drive_left` = 32, `drive_right` = 33. |
| 40 to 49 | 0x28 to 0x31 | Carrie lift and torso | Reserved, nothing defined yet. |
| 50 to 79 | 0x32 to 0x4F | Carrie other joints | Reserved, nothing defined yet. |
| 80 to 126 | 0x50 to 0x7E | unassigned | Update this page before using. |
| 127 | 0x7F | nobody | RobStride factory default. No device may keep it. |
| 253 | 0xFD | host | Host ID used by Seeed's reBot arm software. |
| 255 | 0xFF | host | Host ID used by the RobStride Python SDK. |

## RobStride facts the plan rests on

- A RobStride motor's `CAN_ID` parameter takes 0 to 127 (RS02 manual, parameter table).
- Both drive RS02s arrived at ID 127 (scanned 2026-12-12 and 2026-12-20). A motor left at 127
  will collide with the next new motor plugged in, so every motor is renumbered
  before it joins the robot.
- RobStride's documents disagree on the default (the manual's parameter table says 1,
  the SDK comments say 1 "for most" actuators, both of ours were 127). Scan a new motor
  alone on the bus. Do not assume.
- The private protocol uses 29-bit extended frames. The low byte of the frame ID is
  the destination, and the host puts its own ID in the next byte. The Python SDK
  (`robstride_dynamics/bus.py`) sets `host_id = 0xFF`, with the comment that the
  host ID should be greater than every actuator ID. Host IDs sit above 127, so they
  cannot equal a motor ID.

## The reBot arm's IDs

Source: `Seeed-Projects/reBotArm_control_py`, commit `131dcf2` (2026-11-23), read
on 2026-12-12.

RobStride version (`config/rebotarm_rs.yaml`, `channel: can0`):

| Joint | Motor ID | Model | Host (feedback) ID |
| --- | --- | --- | --- |
| joint1 | 1 | rs-06 | 0xFD |
| joint2 | 2 | rs-06 | 0xFD |
| joint3 | 3 | rs-06 | 0xFD |
| joint4 | 4 | rs-00 | 0xFD |
| joint5 | 5 | rs-00 | 0xFD |
| joint6 | 6 | rs-00 | 0xFD |
| gripper | 7 | rs-00 | 0xFD |

Damiao version (`config/rebotarm_dm.yaml`): motor IDs 1 to 7, and each motor replies
on a feedback ID of 0x11 to 0x17 (17 to 23). That config talks through a serial
bridge (`/dev/ttyACM0`), not `can0`.

What this does and does not establish:

- These are the IDs Seeed's software expects. The motor counts match the hardware
  BOM in the `rebot-devarm` clone (3 x RS06, 4 x RS00). The clone itself holds no
  ID list; it is CAD, URDF and BOM only.
- PickNik's `robstride_hardware_interface` and `RobstrideSDK` were not found as
  public repositories, so nothing from them is used here.
- **TODO: confirm by scanning with the arm connected.** Nobody has read the IDs off
  our arm. Run `RobstrideBus.scan_channel("can0")` with only the arm on the bus and
  check the result is exactly 1 to 7. Until then, the plan keeps Carrie out of 1 to 31
  so that a wrong guess about the arm cannot collide.

## Changing a motor's ID

The SDK ships `examples/change_motor_id.py`. It:

1. Opens the bus without a handshake, with the motor registered at its old ID.
2. Calls `bus.read_id(name)` to prove a motor answers at the old ID.
3. Calls `bus.write_id(name, new_id)`. This sends the set-device-ID frame, with the
   new ID and the host ID packed into the frame ID.
4. Calls `bus.read_id(name)` again to prove the motor answers at the new ID. If it
   does not, it checks the old ID and tells you which state the motor is in.
5. Disconnects without touching torque.

To use it, edit the constants at the top of the script. For a new drive motor:

```python
CHANNEL = "can0"
OLD_MOTOR_ID = 127
NEW_MOTOR_ID = 32      # drive_left; use 33 for drive_right
MOTOR_MODEL = "rs-02"
```

Rules:

- One motor on the bus while you do it. Two new motors both answer at 127, and a
  write could land on both.
- Arm disconnected.
- The change is stored in the motor and survives a power cycle. Check the numbers
  before running.
- Afterwards, scan the bus and check that only the new ID answers. Then label the
  motor with its ID and set `status` in `config/can_devices.yaml`.

Both drive motors are assigned: left is 32 (2026-12-12) and right is 33 (2026-12-20).
Each kept its ID after a power cycle. `forward_sign` in the config records which sign
of motor velocity drives the chassis forward: -1 on the left, confirmed on the floor,
and 1 on the right, from a free spin and still to be confirmed on the floor.
