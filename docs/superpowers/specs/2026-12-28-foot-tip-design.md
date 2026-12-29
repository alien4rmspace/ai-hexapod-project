# The foot: a blunt spigot and a solid cap

Approved 2026-12-28 ("Approve and build"). Decisions doc: R72.

## Why

The robot will mostly walk on floors and pavement (your answer, 2026-12-28). There the 24 mm ball is the right foot,
but its tip wears first, and it is the thinnest part:

- The spigot inside the cap ends in a 45° point 9 mm below the foot centre. That leaves 2.84 mm of TPU at the tip and
  3.74 mm 10° off it. On flat ground the foot always lands within about 10° of the tip (the sim: median 2.8°, max 10.2°).
- The caps print at 3 walls and 15 % infill, so under about 1 mm of skin the thicker parts are mostly infill.

## What changes

1. **The spigot's point is cut 2.9 mm short,** flat and square to the foot axis (`TIBIA_SPIGOT_TIP_CUT` 2.9). The cap's
   socket is still the spigot grown by the press fit, so it follows. TPU at the tip 2.84 → 5.80 mm; 10° off it
   3.74 → 5.70 mm. (Approved as 3 mm. The build showed that the socket's ceiling then bridges 6.08 mm in the print,
   over the 6 mm the project allows TPU without support; at 2.9 it bridges 5.88.)
2. **The caps print solid:** the "foot" print class goes from (3 walls, 15 %) to (3 walls, 100 %). A cap weighs
   7.1 g (5.1 before), 12 g more on the robot.
3. **The rest pad keeps its settings** (3 walls, 15 %) under a class of its own, "pad". It shared the feet's.

## What doesn't

The foot's outside (a 24 mm ball), the leg's length, the cross-bolt and its nut, the press fit, the 2 mm minimum wall,
the walk, and the sim's friction.

## Approaches

- **Blunt the spigot and print solid (picked).** The most rubber where it wears, nothing outside changes. The shank
  changes too, so it is best done before the legs are printed.
- **Print solid only.** No new parts, but 2.84 mm at the tip.
- **A tread.** On a hard floor the ball touches over a spot about 3-4 mm wide (a Hertz estimate), so grooves take
  rubber away where it wears.
- **A bigger foot.** It pays off on soft ground. The cap already passes 1.12 mm from the body at the tightest fold.

## Mixing old and new parts

A new cap on an old (pointed) shank stops 3 mm short: file 3 mm off the point. An old cap on a new shank leaves a 3 mm
hollow over the tip: print the new cap.

## Not modelled

Wear, the TPU's real grip, and soft ground. Print one cap with leg 1, check the fit, and drag it over the real floor
and pavement before printing the other five.
