# Decision log

The dates below record the choices behind the [current prototype](README.md).
Option letters are local to each part.

| Date | Decision and reason |
| --- | --- |
| 2026-10-14 | Start with one B601-RS arm and an RS02 differential drive so transport and grasping can be tested before adding a second arm. |
| 2026-10-15 | Put the drives at the front and casters at the rear. This lets the base pivot near the work instead of turning about its geometric centre. |
| 2026-10-16 | Fit the right arm first on a 45° face. It can hang at rest and reach across the body. Require a tucked travel pose. |
| 2026-10-16 | Limit payload by reach in software to keep the base narrow enough for doorways. Use a known block and two tables for the first delivery test. |
| 2026-11-05 | Build the base first. Allocate space for the IQ-9075 and Mid-360 so compute and localization can run onboard. |
| 2026-11-05 | Put the motor inside the wheel to keep the tire close to the base. |
| 2026-11-06 | Leave only running clearance around the fixed motor body. Omitting a spare bearing seat leaves more room for a printable rim. |
| 2026-11-07 | Allow countersinks in otherwise flat clamp parts. They keep the screw heads clear and preserve the option of using sheet metal. |
| 2026-11-08 | Choose hub I. Its two flat faces clamp a replaceable solid tire without glue. |
| 2026-11-11 | Reuse Boreas and its free rocker to retain ground contact on uneven floors. Locate new motor mounts from existing posts and plate holes. |
| 2026-11-11 | Keep the battery inside the deck outline to avoid rear overhang. Fix the spine for early fit tests and reserve the axle midpoint for future yaw. |
| 2026-11-15 | Set the seat to 114 mm after hoop trials. Reduce the clamping faces to 122 mm to clear the tire shoulders. |
| 2026-11-18 | Choose cable exit C so both leads fit below the deck and above the tub floor. |
| 2026-11-19 | Choose plane B after a tire fit check. It narrows the drive without cutting the plate. Chamfers clear the sheet metal and wider channels admit a driver extension. |
| 2026-12-12 | Assign 32 to the left drive and reserve 33 for the right to avoid arm IDs and the factory address. Order the second motor after the loaded left drive tests. |
| 2026-12-13 | Choose spine A with a printed PPA-CF foot. The existing four M6 holes centre the post without drilling. Check the fit in PLA first. |
| 2026-12-13 | Use a stock 1500 mm metric bar uncut. A front camera bracket keeps the viewing height independent of the bar end. |

## Superseded options

- **Base A (plywood plank), B (two decks) and C (frame)** gave way to the existing low Boreas chassis.
- **Battery tail** extended the footprint. Both remaining layouts fit on deck.
- **Hokuyo scanner pair and Jetson AGX Orin** gave way to the available Mid-360 and IQ-9075.
- **One-piece machined cup and outboard hubs A–C** gave way to a printable ring around the motor.
- **Hub D** reserved space for an extra bearing. **Hub E** assumed a simpler scooter tire profile.
- **Hub F** had too little wall for clamp bolts. **G** used a pocketed rim. **H** required a bonded tread strip.
- **118 mm seat and 124 mm faces** were too large for the actual tire and lip.
- **Cable exit A** routed a lead over the plate edge. **Exit B** exposed a lower plug beneath the mount.
- **Wheel plane A** left the wheels too far out. **Plane C** required a plate cut.
- **Overslung and upward-sloping mounts** prevented a free hang. **Straight side mounts** limited cross-body reach.
- **Powered lifting column and yaw stage** are deferred while the fixed prototype tests the layout.
- **Spine B (sliding sled) and C (through-deck post)** required new holes or a cutout. The original bought foot for A also required drilling.
- **Shorter posts and a top-mounted camera** coupled the viewing height to the post length.
