---
slug: /stability
---

# Mass and stability

**The model predicts a forward tip at full extension with 1 kg in the hand,
even with the battery at the rear.** A close pick makes a large difference.
For a 0.2 kg block 150 mm onto a table with the nose against the edge, the
estimated margin is 56 mm with the rear battery.

## Mass budget

Only the 19.5 kg base was weighed as a complete assembly. The figures below
use the [fixed spine](spine.md) with one right arm and exclude payload.

| Item | Mass | Basis |
| --- | ---: | --- |
| Test base | 19.5 kg | Measured with supply, one RS02 drive, opposite pivot wheel and casters |
| Spine assembly | 8.0 kg (est.) | Includes foot, shoulder mount, computer, camera, tray, stop switch, cables and fasteners |
| B601-RS | 6.7 kg | Nominal |
| **Robot on bench power** | **34.2 kg (est.)** | Test base plus spine and arm |
| **Robot with rear battery** | **38.6 kg (est.)** | Same model plus a 4.35 kg pack, rounded |

The spine estimate assumes a light extrusion at 2.12 kg/m, or about 3.2 kg
for the bar alone. The battery case adds the pack to the measured base
without subtracting the bench supply. Replacing the pivot wheel and removing
the supply will change both mass and balance.

## Static tipping margins

The calculation projects the centre of mass onto a level floor. It treats the
two drive contacts and the free rocker's pivot as a support triangle. The
margin is the shortest signed distance to an edge. **Negative means the
projection is outside the triangle.** The design uses 50 mm as a comparison
target. Positive margins below 50 mm leave less room for motion or error.

| Pose | Bench power (est.) | Rear battery X (est.) |
| --- | ---: | ---: |
| Arm hanging, empty | 42 mm | 66 mm |
| Close table pick, 0.2 kg | 31 mm | 56 mm |
| Full forward reach, empty | −17 mm | 14 mm |
| Full forward reach, 1 kg | −44 mm | −11 mm |
| Full forward reach, 2.5 kg | −81 mm | −46 mm |
| Full right reach, 2.5 kg | 29 mm | 31 mm |

The front edge is the axle line. With the arm hanging, the model puts the
centre of mass 42 mm behind that line and 414 mm high on bench power (est.).
The rear pack shifts it to 66 mm behind and 389 mm high (est.). Braking or
a downhill slope can use up that margin. With the arm hanging, the estimated
forward tipping thresholds under braking are 0.10 g and 0.17 g respectively.
These thresholds describe the model and have yet to be tested.

## Assumptions to verify

- The base centre of mass is assumed to be 119 mm behind the axle. The pack
  centre is 255 mm behind it in [layout X](base.md). The results do not cover
  a side-mounted pack.
- The model places the shoulder 150 mm forward of the axle and 161 mm to the
  right of centre (est.). Full extension uses an estimated 812 mm from the
  shoulder joint to the fingertips. Verify the actual fingertip distance on
  the mounted arm before comparing it with the nominal 754 mm reach.
- At full extension with 2.5 kg, the bending moment at the foot is about
  53 N·m (est.). The light bar alone deflects about 0.9 mm fore–aft or
  3.5 mm sideways at the shoulder (est.). Foot compliance and twist are
  unmodelled.

These are design estimates. The arm has yet to perform the pick on this
base. Weigh the assembled robot and measure the rear caster load with the
drive wheels at the same height. Use those readings to update the model,
then verify reach, payload and stopping limits before setting them in software.
