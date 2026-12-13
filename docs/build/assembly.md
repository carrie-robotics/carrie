---
sidebar_label: Assembly
description: Step-by-step assembly of a Carrie drive corner and the prototype spine foot, with every fastener and tool.
---

# Assembly guide

This page covers one drive corner and the spine foot. A drive corner is a
printed motor mount, a RobStride RS02 motor and a hub I wheel. The drawings
show the left corner. The right corner is its mirror image and takes the same
fasteners.

Print the parts from the [prints page](prints.md) and buy the hardware on the
[bill of materials](bom.md) first.

## Status · 13 December 2026

- The left drive corner is built. It moved the base under load on
  12 December 2026, with a PLA hub on a PPA-CF mount. The
  [test results](../design/drive.md) are on the drive page.
- The right corner is not built. Its motor is on order.
- The spine foot is a prototype. Nobody has printed or test-fitted it.
- The step drawings show the mount as it stood on 18 November 2026. The final
  mount moved the seat wall 12 mm inboard, widened the two rail channels to
  8 mm and trimmed the tower corners. The parts still go together the same way
  and in the same order. The drawings have not been redrawn.

*(est.)* marks a number worked out from RobStride's CAD model or from the mount
model. Nobody has measured it on the parts.

## Drive corner fasteners

Counts are for one corner. Double them for the robot.

| # | Fastener | Size | Per corner | What it joins | Tool | Step |
| ---: | --- | --- | ---: | --- | --- | ---: |
| 1 | Clamp screw | M4 × 55 flat head, hex socket, ISO 10642 | 6 | Inboard ring, through the printed ring, to the outboard plate | 2.5 mm hex | 12 |
| 2 | Clamp nut | M4 hex nut, 7 mm across flats | 6 | Ends of the clamp screws, on the plate's outer face | 7 mm wrench | 12 |
| 3 | Washer | M4 flat, 9 mm outside | 12 | Six under the clamp nuts, six under the output screw heads | | 12, 13 |
| 4 | Output screw | M4 × 25 socket head cap screw | 6 | Plate and 14.3 mm spacer to the motor output, on a 24 mm circle | 3 mm hex | 13 |
| 5 | Motor screw | M3 × 18 socket head cap screw (est.). M3 × 20 also fits | 6 | Motor's rear rim, on a 73 mm circle, to the mount's seat wall | 2.5 mm hex, long | 4, 5 |
| 6 | Post bolt | M5, 50 mm under the head, flanged button head, Torx | 2 | Mount's towers to the tub's two M5 posts, 110 mm apart | Torx key, T25 (est.) | 9 |
| 7 | Heat-set insert | M6, about 12.7 mm long (est.), for an 8.0 mm bore | 2 | Set into each tower top | Soldering iron | 1 |
| 8 | Top plate screw | M6 × 20 socket head cap screw (est.). Length not settled | 2 | Top plate, through its two holes by the wheel cutout, into the inserts | 5 mm hex (est.) | 11 |
| 9 | Locating pin | 8 mm dowel. Length not settled | 1 | Mount's underside to the oblong hole in the tub tab | | 6 |

The post bolts are the Boreas's own, kept from the old side blocks. Every new
screw is hex socket drive.

**Tools.** 2.5 mm, 3 mm and 5 mm hex keys, a 7 mm wrench, the Torx key that
fits the post bolts, a soldering iron, and 4.3 mm and 4 mm drills to clean the
printed holes.

Three things are not in the table. The three pan-head screws on the motor's
rear rim belong to the motor, and the mount has pockets for their heads. The
tub's M5 posts are pressed into the Boreas sheet metal. Three 4 mm dowel pins
per wheel would be needed only if the output's three plain holes turn out to be
pin holes.

## Drive corner steps

Fit the motor into the mount on the bench. Two of the six motor screws sit
behind the mount's rail. Once the mount is on the base, the tub floor is about
4 and 6 mm below them, and a hex key cannot turn a full circle there.

### On the bench

**1. Two inserts.** Press the two M6 heat-set inserts straight down into the
tower tops with a soldering iron. Stop flush or just below the surface and let
them cool.

![The mount with a heat-set insert above each of its two tower tops and arrows pointing down](../images/assembly/step-01.png)

**2. Plug in both cables.** Stand the motor on its output face on something
soft. Fit both plugs now. They pass through the mount with the motor.

![The motor lying output face down with its two cables plugged into the sockets on its rear rim](../images/assembly/step-02.png)

**3. Mount over the motor.** Lower the mount over the motor, panel down, and
feed each cable up through its window. The socket with one screw beside it
goes to the front. The mount's cut corner is its rear. The motor sits flat
only one way, with the sockets fore and aft and the front one 4 degrees up.

![The mount lowered over the motor with one cable through each window](../images/assembly/step-03.png)

**4. Two screws through the rail.** Screws 1 and 3 go down the channels in the
rail. Put each screw on the end of the 2.5 mm hex key and lower it down its
channel. Give it a few turns only.

![A motor screw on the end of a hex key going down a channel through the mount's rail](../images/assembly/step-04.png)

**5. Four more, then tighten.** Screws 2, 4, 5 and 6 go in from the open bay.
Tighten 1 to 6 in order. Snug is enough. Stop if a screw bottoms.

![The six motor screws numbered in tightening order around the motor's rear rim](../images/assembly/step-05.png)

**6. The pin.** Turn the mount over and push the dowel pin into the hole under
the rail.

![The mount turned over with the dowel pin above the hole in the underside of the rail](../images/assembly/step-06.png)

### On the base

**7. Old side block off.** Take the top plate off. Undo the old side block's
two long Torx bolts and keep them.

![The tub's side tab with its two M5 posts and oblong hole, the old side block lifted away](../images/assembly/step-07.png)

**8. Mount over the posts.** Lower the mount over both posts, with the pin in
the oblong hole. It sits flat on the tab with the panel toward the wheel.

![The mount with its motor lowered onto the two posts, the pin lined up with the oblong hole](../images/assembly/step-08.png)

**9. Two long bolts.** Drop the two Torx bolts down the towers and screw them
into the posts.

![A long Torx bolt above each tower with arrows pointing down into the posts](../images/assembly/step-09.png)

**10. Cables into the tub.** Each cable turns in its notch, crosses the bay
and drops into the tub. Keep the tower tops clear. The plate lands on them.

![Both cables leaving the mount sideways and crossing the bay into the tub](../images/assembly/step-10.png)

**11. Top plate on.** Two M6 screws go through the plate's holes into the
inserts.

![The top plate above the mounted motor with two M6 screws above its holes](../images/assembly/step-11.png)

### The wheel

**12. Build the wheel.** Run a 4.3 mm drill through the printed M4 holes and a
4 mm drill through the three plain holes. Press the printed ring into the
tire. It is a light press fit on the 114 mm seat, and no fitting tool exists
yet. The ring's open pockets face the inboard ring. Put the inboard ring on
that side with its countersinks facing out, and the plate on the other side.
Push the six flat-head screws through from the inboard ring. Fit a washer and a
nut to each on the plate.

![Hub I taken apart along its axle with six long flat-head screws, the inboard ring, the printed ring, the tire, the plate, six washers and six nuts](../images/assembly/step-12.png)

**13. Wheel onto the motor.** Put the six cap screws, each with a washer,
through the plate and the spacer. Slide the wheel over the motor and screw
into the output. The screws hold by about 3.5 mm of thread (est.), so tighten
gently.

![The built wheel sliding over the motor with six cap screws and washers going through the plate and spacer](../images/assembly/step-13.png)

**14. Done.** Spin the wheel by hand. In the final model the tire runs about
4.6 mm from the mount's panel and the hub's inboard ring about 3 mm. The tire
passes about 3 mm from the sloped edge of the top plate behind the wheel well.

![The finished corner with the wheel on, seen from outside below the top plate](../images/assembly/step-14.png)

To take a motor out later, the top plate comes off and the mount lifts off its
posts.

## What is estimated or open on the drive corner

- **M3 × 18 motor screws.** Through the 10 mm seat wall an 18 mm screw takes
  about 6.5 mm of thread, or 7 mm for the two behind the rail. RobStride's CAD
  model shows the holes 28 mm deep. The real thread depth is not measured.
  M3 × 20 takes 2 mm more and is the length most screw assortments carry.
- **M4 × 25 output screws.** They take about 3.55 mm of thread because the CAD
  model shows the output's threads only 4 mm deep. Measure one with a screw and
  calipers before relying on this length.
- **M4 × 55 clamp screws.** The clamped stack is 49.7 mm, so 1.3 mm of thread
  shows past the nut. The screws bought are partially threaded, with 14 mm of
  thread at the tip. The nut still lands fully on thread with 9.5 mm of thread
  inside the clamp. M4 × 60 also works and stands 5 mm further out.
- **Top plate screws.** The plate's two holes have a 7.8 mm plain bore above an
  M6 thread. What the Boreas had in them is not recorded. If it was a screw
  with a plain 8 mm shank, the insert must sit lower. Length and head type wait
  on that.
- **Locating pin.** The final mount's pin bore is 4 mm deep and the tab is
  about 2 mm thick (est.). The earlier 10 to 14 mm length was worked out for an
  8 mm bore and no longer applies.
- **Post bolts.** The Torx size and head diameter are not measured. The towers
  allow a 13 mm head (est.).
- **Hex key reach.** A check on the 18 November model found that all six motor
  screws slide straight to their seats and that a standard 2.5 mm key reaches
  each one with 23 mm of its long arm outside the mount. The check has not been
  rerun on the final mount.
- **Cables.** They leave sideways through the mount, so unplugging a motor at
  the motor end means taking the corner apart. The alternatives are to unplug
  at the far end of the cable or to redesign the mount with a removable motor
  plate. That choice is open.
- **Insert fit.** Check the CNC Kitchen M6 insert in the 8.0 mm bore before
  setting both.

## Spine foot

**Prototype, not yet test-fitted.** The foot is modelled and sliced. Nobody
has printed it, and the post had not arrived when this was written. Treat
every step below as the plan.

The foot is one PPA-CF part. A socket 110 mm tall with 8 mm walls stands on a
180 × 150 × 10 mm flange with eight ribs. The post passes through the socket
and stands on the aluminium top plate, so the plate carries the weight and the
foot carries the bending. The plastic has no threads and takes no inserts.

![The printed foot from above on the top plate, over the four existing M6 holes](../images/assembly/spine-foot-plan.svg)

*From above, front to the right. 1, the two axle-row holes, 330 mm apart.
2, the flange. 3, the plate's four existing M6 tapped holes, 62.5 mm apart
fore and aft and 105 mm across. 4, a sight notch on each edge marking the
post's middle. 5, the post in its socket. The dashed circle is a 200 mm hole
planned for a later yaw ring.*

![The printed foot from the robot's right side, the post through the socket down to the plate](../images/assembly/spine-foot-side.svg)

*From the right side. 6, the post standing on the plate. 7, the socket wall.
8, a rib. 9, an M8 screw into a T-nut in the post's slot. 10, an M6 screw into
the plate.*

### Spine foot fasteners

| Fastener | Size | Count | What it joins | Tool |
| --- | --- | ---: | --- | --- |
| Socket head cap screw | M6 × 20 | 4 | Flange into the top plate's four M6 holes | 5 mm hex |
| Flat washer | M6, 12 mm outside | 4 | Under those heads. A wider washer touches a rib | |
| Socket head cap screw | M8 × 20, full thread | 12 | Socket wall into the post's T-nuts | 6 mm hex |
| Flat washer | M8, 16 mm outside | 12 | Under those heads | |
| T-nut | M8 roll-in with spring ball, 40 series, 8 mm slot | 12 | In the post's six slots, two per slot | |

Use spring-ball T-nuts. The socket covers the slots, so each nut has to be in
place before the post goes in, and a plain nut slides down a standing bar.

![The bar inside the foot's socket, cut across at a row of screws, with M8 screws reaching through the wall into T-nuts](../images/assembly/spine-bar-fit.svg)

*Cut across at a row of socket screws, seen from above. 1, the bar, drawn
from the seller's dimension drawing. 2, the socket wall. 3, an M8 × 20 screw
with a washer. 4, a T-nut under the slot's lip. 5, a relief hole in each
socket corner. 6, one of the bar's two 6.8 mm bores. 7, a slot drawn with its
screw left out.*

An M8 × 20 screw reaches 10.2 mm into the slot. That is past the lip, into
the nut and 4 mm short of the slot's floor. M8 × 16 would not reach the nut.
M8 × 25 would hit the floor before it clamps.

### PLA checks first

Print the two [PLA test parts](prints.md) before the PPA-CF foot.

**Hole template**, on the top plate:

1. Lay it over the four holes and start an M6 screw in each by hand. Four
   screws starting by hand confirms the 62.5 × 105 mm pattern.
2. Lay a straightedge across the two notches on the long edges. It should run
   over both axle-row holes.
3. Measure from each axle-row hole to the template's near edge. Equal
   distances mean the post is centred side to side. A photo of the plate
   suggests the pattern sits about 2.4 mm to the right (est.).
4. Check that the outline and the window clear every screw head on the plate.
   The outline is the foot. The window is where the post stands.

**Socket ring**, on the bar:

1. Slide it over the bar's end. It should go on by hand with a little play,
   and rattle by less than about half a millimetre.
2. Put a T-nut in each of the six slots, 10 mm from the end, and an M8 × 20
   screw with a washer through each hole. Each screw should find its nut and
   pull tight before it runs out of thread.

The socket is 80.5 × 40.5 mm inside. If the bar measures more than
80.3 × 40.3 mm, the foot needs a larger socket and a new slice.

### Fitting the foot

1. Put the T-nuts into the post's slots, 38 and 88 mm from its bottom end.
2. With the bar lying on the bench, slide the foot onto it until the bar's end
   is flush with the flange's underside. Tighten the twelve M8 screws.
3. Stand the foot and post on the plate over the four holes. The foot is the
   same front to back, so either way round works.
4. Fit the four M6 × 20 screws with washers. Snug is enough, about 4 N·m
   (est.), because the heads sit on plastic.

### What is open on the spine foot

- The bar's real size, slot opening, lip thickness and mass. The seller's
  drawing gives nominal sizes only.
- The socket fit. It is drawn 0.25 mm larger than the post on each side
  (est.).
- Whether the four-hole pattern is centred between the wheels. The PLA
  template answers it.
- The stiffness of the printed foot and its screws under the arm's load. It
  is not computed.

The [spine page](../design/spine.md) has the reasons for this layout.
