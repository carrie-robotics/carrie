# Drive corner fasteners

Every screw, bolt, nut, washer and insert in one drive corner: hub I (plate, spacer,
printed ring, inboard clamp ring, tire) and the final Boreas motor mount (plane B,
corner trim of 2026-11-19, cables kept as built through exit C). The left and right
corners take the same parts; the right mount is a mirror image of the left.

List compiled 2026-12-07. It did not change the CAD, and nothing was sliced or printed
for it.

## Status

- **Build plan:** the first drive corner was meant to test the drive wheel before a
  second motor was bought. As of 2026-12-12 the second RobStride 02 motor is ordered, so
  both corners are now planned. The PPA wheel print has not started.
- **Ordered 2026-12-07:** 20 × M4 × 55 flat-head hex socket screws (McMaster 92125A373,
  2 packs), due Thursday 2026-12-10.
- **Owned:** only the four long M5 Torx bolts from the Boreas side blocks are confirmed.
  Every other row is marked *unconfirmed*.

## How to read the tables

Each diagram sits with the rows it shows. *Per side* is one drive corner. *Total* is both
corners. *(est.)* marks a number worked out from RobStride's CAD model or from the mount,
not measured on the parts. The last column gives McMaster-Carr part numbers, 18-8
stainless, with prices checked on 2026-12-07.

## 1. Hub I clamp: rows 1 to 3

![Hub I taken apart along its axle: six long flat-head screws, the inboard ring, the printed ring, the tire, the plate, six washers and six nuts](images/drive-corner-fasteners/hub-clamp.png)

*Hub I clamp: rows 1 to 3. The flat heads sit in the inboard ring's countersinks; the
nuts and washers sit on the outer plate.*

| # | Part | Size and thread | Length | Head | Material | Per side | Total | What it joins | Tool | Status | McMaster-Carr, 18-8 stainless |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | Clamp screw | M4 × 0.7 | 55 mm. The stack is 49.7 mm, so 1.3 mm of thread shows past the nut. 60 mm also works and stands 5 mm further out. McMaster-Carr stocks 55 mm (92125A373, partially threaded; see the last column) | Flat (countersunk) head, hex socket drive (2.5 mm), ISO 10642 / DIN 7991, sits flush in the inboard ring's 9 mm countersinks | Not specified | 6 | 12 | Inboard flat ring, through the printed ring's six passages (100 mm circle), to the outer plate. Clamps the tire between the two rings | 2.5 mm hex | Ordered 2026-12-07: 2 packs (20 screws) of 92125A373, due Thursday 2026-12-10 | **92125A373**, pack of 10, $11.95. Need 2 packs = $23.90. Hex drive, ISO 10642, 8 mm head, 90 degrees. **Partially threaded**: 14 mm of thread at the tip, length from the top of the head. Check: the thread starts 41 mm from the head top, inside the printed ring; the nut sits 50.5 to 53.7 mm, fully on thread, 1.3 mm past it; 9.5 mm of thread lies inside the clamp, so the nut has room to tighten. The 8 mm head sits about 0.5 mm below flush in the 9 mm countersink, which shifts all of this 0.5 mm deeper and still passes. **Works.** Fallback only if it did not: 92010A818, fully threaded but Phillips, pack of 25, $10.50 |
| 2 | Clamp nut | M4 × 0.7 | Plain hex nut, 7 mm across flats | n/a | Not specified | 6 | 12 | Ends of the clamp screws, on the outer plate's outboard face | 7 mm wrench | Unconfirmed | **91828A231**, DIN 934, pack of 100, $7.25. Need 1 pack |
| 3 | Washer under clamp nut | M4 flat washer | n/a | n/a | Not specified | 6 | 12 | Between each clamp nut and the printed plate | | Unconfirmed | **93475A230**, 9 mm OD, pack of 100, $3.93. Need 1 pack, which covers rows 3 and 5 (24 washers) |

## 2. Wheel onto the motor: rows 4 and 5

![The built wheel sliding over the motor, six cap screws with washers through the plate and spacer into the motor's output](images/drive-corner-fasteners/hub-output.png)

*Wheel onto the motor: rows 4 and 5, through the plate and the boss spacer into the
output.*

| # | Part | Size and thread | Length | Head | Material | Per side | Total | What it joins | Tool | Status | McMaster-Carr, 18-8 stainless |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 | Output screw | M4 × 0.7 | 25 mm, takes about 3.55 mm of thread *(est.)*: the output's threads are 4 mm deep in RobStride's CAD model, not measured on the motor | Socket head cap screw, hex socket drive (3 mm) | Not specified | 6 | 12 | Outer plate and the 14.3 mm boss spacer to the RobStride 02 output (24 mm circle) | 3 mm hex | Unconfirmed. The first wheel was fitted on 2026-11-19, so likely on hand | **91292A122**, pack of 100, $14.28. Need 1 pack |
| 5 | Washer under output screw | M4 flat washer | n/a | n/a | Not specified | 6 | 12 | Under each output screw's head, on the plate (the flat plate has no counterbores) | | Unconfirmed | Same pack as row 3 (93475A230) |

## 3. Motor into the mount: row 6

![The motor in the mount seen from the tub side, six numbered motor screws going into the seat wall, two of them down channels through the rail](images/drive-corner-fasteners/mount-m3.png)

*Motor into the mount: row 6, screws 1 to 6. Drawn on the 2026-11-18 mount, before
plane B moved the seat wall 12 mm inboard and the corners were trimmed. The six screw
positions on the motor, the two rail channels (now 8 mm) and the order are the same.*

| # | Part | Size and thread | Length | Head | Material | Per side | Total | What it joins | Tool | Status | McMaster-Carr, 18-8 stainless |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 6 | Motor screw | M3 × 0.5 | 18 mm *(est.)*: through the 10 mm seat wall it takes about 6.5 mm of thread (7 mm for the two behind the rail). RobStride's CAD model shows the holes 28 mm deep; the real thread depth is not measured. M3 × 20 also fits | Socket head cap screw, hex socket drive (2.5 mm), ISO 4762, 5.5 mm head (the rail channels are 8 mm, wide enough for a screwdriver extension) | Not specified | 6 | 12 | RobStride 02's rear rim (six threaded holes, 73 mm circle) to the mount's seat wall. Two go in down the channels through the rail, on the bench | 2.5 mm hex, long | Unconfirmed. Six M3 screws were started by hand on the ring coupon on 2026-11-18; their length was not recorded | **91292A029**, pack of 100, $9.04. Need 1 pack |

## 4. Mount onto the Boreas: rows 7 to 10

| | |
| --- | --- |
| ![The mount on the tab, a long bolt above each tower with arrows down](images/drive-corner-fasteners/mount-bolts.png)<br>*Row 7: two long Torx bolts down the towers into the posts.* | ![The mount standing as on the robot, two threaded inserts above its two tower tops with arrows down](images/drive-corner-fasteners/mount-inserts.png)<br>*Row 8: two inserts into the tower tops.* |
| ![The top plate above the mount and two screws above the plate, arrows down](images/drive-corner-fasteners/mount-plate-screws.png)<br>*Row 9: two screws through the top plate into the inserts.* | ![The mount turned over, a short pin above the hole in the rail's underside](images/drive-corner-fasteners/mount-pin.png)<br>*Row 10: the pin into the hole under the rail.* |

*Drawn on the 2026-11-18 mount, before plane B moved the seat wall 12 mm inboard and the
corners were trimmed; where these parts go is the same.*

| # | Part | Size and thread | Length | Head | Material | Per side | Total | What it joins | Tool | Status | McMaster-Carr, 18-8 stainless |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 7 | Long post bolt | M5 | 50 mm under the head (measured, reading 2 of 2026-11-15) | Flanged button head, Torx. Head diameter not measured: the towers allow 13 mm *(est.)*; Torx size not measured (T25 *(est.)*) | Boreas original | 2 | 4 | Mount's towers down onto the tub's two M5 press-in posts (110 mm apart) | Torx key | Owned: the old side block's bolts, kept | Owned. None to buy |
| 8 | Heat-set insert | M6 | 12.7 mm *(est.)*, for the 8.0 mm bore (25 mm deep, so a long screw cannot bottom) | n/a | Brass *(est.)* | 2 | 4 | Set into each tower top; takes the top plate's screw | Soldering iron | Owned: some on hand (CNC Kitchen) | Not from McMaster: CNC Kitchen M6, check the 8.0 mm bore fit |
| 9 | Top plate screw | M6 × 1.0 | Not settled. 20 mm drawn *(est.)* through the 10 mm plate. Depends on what went into the plate's two holes on the Boreas (a 7.8 mm plain bore sits above the M6 thread there): if it was a screw with a plain 8 mm shank, the insert must sit lower | Socket head cap screw, hex socket drive (5 mm); head height not settled, socket cap drawn *(est.)* | Not specified | 2 | 4 | Boreas top plate, through its two existing holes by each wheel cutout (139.3 mm apart), into the inserts | 5 mm hex *(est.)* | Unconfirmed. Possibly the Boreas's own screws from those holes | **91292A137**, M6 × 20, pack of 25, $6.88. Need 1 pack. Priced at the drawn 20 mm; the length is still not settled |
| 10 | Locating pin (not a screw, listed so the bag is complete) | 8 mm dowel | Not settled for plane B: the mount's pin bore is now 4 mm deep (was 8), plus a 2 mm tab *(est.)*. The earlier 10 to 14 mm figure was worked out for the 8 mm bore | n/a | Not specified | 1 | 2 | Mount's underside to the tub tab's oblong hole | | Unconfirmed | Not priced: the length is not settled |

## Totals to have on the bench, both corners

- 12 × M4 × 55 flat-head socket screw (ordered: 20, due 2026-12-10)
- 12 × M4 × 25 socket head cap screw
- 12 × M4 hex nut
- 24 × M4 flat washer
- 12 × M3 × 18 socket head cap screw *(est.)* (or M3 × 20)
- 4 × M6 heat-set insert, about 12.7 mm long, for an 8 mm hole *(est.)*
- 4 × M6 top plate screw, length not settled
- 4 × M5 × 50 Torx bolt (owned, from the Boreas)
- 2 × 8 mm dowel pin, length not settled for plane B
- Keys: 2.5 mm hex (M3 motor screws, M4 flat heads), 3 mm hex (M4 output screws), 5 mm
  hex (M6 top plate screws, if they stay socket cap), a 7 mm wrench (M4 nuts), and the
  Torx key that fits the Boreas M5 bolts (T25 *(est.)*, not measured)

Every new screw is hex socket drive; the four Boreas M5 bolts stay Torx, as they are.

## Prices and sourcing

McMaster-Carr prices are for 18-8 stainless throughout, checked on 2026-12-07, before
shipping and tax. **Total for the McMaster parts: $65.28** (rows 1 to 6 and 9; $23.90 of
it, row 1, is ordered). The inserts come from CNC Kitchen, the M5 bolts are owned and the
pin is not priced.

The rest of the screws will likely come from a generic Amazon assortment of 304 stainless
socket head screws instead, so treat the McMaster total as a reference price. Kits carry
M3 × 20, not 18: use it (it also fits, with 2 mm more thread). A kit needs 12 per size for
both corners (M3 × 20, M4 × 25, M4 nuts; 24 M4 washers; 4 M6 screws), or 6 per size for
one corner (12 washers, 2 M6). Check the count per size before buying.

## Not on this list

- The three pan-head screws already on the motor's rear rim, by the cable sockets. They
  belong to the motor; the mount has pockets for their heads.
- The tub's two M5 posts per side, which are pressed into the Boreas sheet metal.
- Three 4 mm dowel pins per wheel, only if the output's three plain holes turn out to be
  pin holes. Not needed otherwise.

## Sources

Hub I's print notes and geometry (screws, stack, thread engagement); the Boreas mount
model (bolt, insert, M3 and pin sizes) and its assembly notes (screw lengths, tools, what
is still open); bench readings of the Boreas taken 2026-11-11 and 2026-11-15. Those design
files are not in this repository yet. Materials are not specified anywhere in the design.
