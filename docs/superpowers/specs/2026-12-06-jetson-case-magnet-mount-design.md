# Jetson in its case on the deck, held by magnets: design

Date: 2026-12-06. Status: approved by the user, 2026-12-06. The build plan
(`docs/superpowers/plans/2026-12-06-jetson-case-magnet-mount.md`) settles six details found while planning; see its
"Calls made while planning".
Builds on the `deck-electronics` branch (its design: `2026-12-06-deck-electronics-design.md`; its plan:
`2026-12-06-deck-electronics.md`), and starts once that branch is merged into main.

## Why

The Jetson Orin Nano Super Developer Kit now rides in a printed case, the user's download "Orin_nano_case": a
cover ("main", 114 x 103 x 34.77 mm) and a 4 mm base, joined by four M3 screws in heat-set inserts. The user wants
the case on the robot, with the cover held by 6 x 2 mm N52 disc magnets instead of screws, so it comes off
without tools.

## What the user decided (2026-12-06)

- **The plate is the deck** (the ASA plate on four posts that carries the Jetson, `cad/parts/deck.py`). The
  body's own top plate has only 29 mm under the deck, and the cover alone is 34.77 mm tall.
- **The deck replaces the case's base.** The base is not printed. The cover's rim stands on the deck, and its
  magnets meet magnets in the deck.
- **The deck magnets stand proud; the deck is not thickened** (the user's idea). Each deck magnet sits in a
  1 mm pocket and stands 1 mm above the deck. The cover's pockets are deep enough to take that 1 mm, so the
  rim sits flush on the deck, and the proud magnets act as locating pins.
- **The kit's bottom is flat** (the user checked theirs). It drops into a 1 mm recess the shape of its bottom.
- **The ports face the robot's left (+y)**, with the case lengthwise at the deck's front edge.
- **The cover is made by a script that edits the user's downloaded mesh** (approach 1 below).
- **This builds on `deck-electronics`**, after that branch merges. That branch removes the ESP32, both bucks, the
  Waveshare adapter and its reserved twin, the kill switch and its cradle, and the deck's rear part. It adds two
  stacked URT-2s, the PDB-XPW and the Jetson's diode.
- **The PDB-XPW hangs under the deck.** `deck-electronics` puts it beside the Jetson on the left, which is where
  the port plugs now need room.
- **The deck prints right side up, and its four posts become separate printed tubes.** This lets the recess and
  the pockets face up when printed.
- **No measured kit height.** If the kit rattles in the case, a 1 mm foam pad goes between its top and the
  cover's ceiling, clear of the fan.

## Goals

1. A modified cover: four magnet pockets in place of the insert holes, the old holes filled, everything else as
   the case's designer drew it. It is written as a printable 3MF that is never committed.
2. The deck carries the case: a 1 mm recess for the kit, four magnet pockets under the cover's, separate post
   tubes, and `deck-electronics`' parts re-fitted round the case.
3. The model's checks, mass and README follow the change.

## Non-goals

- The case's base is not used or changed.
- `deck-electronics`' parts keep their sizes, masses and mounting, except where the case forces a move (below).
- The Wi-Fi antenna mounts are out of scope.
- The magnets' pull is not analysed. N52 6 x 2 discs pull roughly 1 kg each pair (unverified), and the cover is
  well under 100 g.

## Anti-goals

- No change to how the kit fits the case. The case already fits the kit; the edit must not move a wall, rib, vent
  or port opening.
- No case mesh, original or modified, in git. Its license is unknown and the repo is public, so it follows the
  Fin-Ray files' rule.

## Approaches (the user picked 1)

1. **Script the edit on the downloaded mesh.** Read the 3MF, sew the triangles into a solid, fill the old holes,
   add material where the pockets need it, cut the pockets and write a 3MF. It changes only what must change,
   on a case that already fits, and it re-runs if a number changes. A probe on 2026-12-06 sewed the mesh into a
   valid closed solid of the mesh's own volume (76690.6 mm³) in under 2 s, and a test pocket cut came out valid.
2. **Redraw the cover in build123d.** It would be ours and publishable, but it means re-measuring every vent, port
   opening and rib, with a real risk of losing the fit.
3. **Edit it by hand in Bambu Studio** with cylinder cut-outs. It is fast, but it can't add material, records no
   numbers, and the checks can't see it.

## Measured from the case (main, `Orin_nano_case_main (1).3MF`, 59194 B, sha256 `f9e736aa18e4a946c1a7b48b75f7ba6a72ff7e091f908fa5a0d4d40499866ce5`)

The case is one mesh: 1623 vertices, 3304 triangles. It is printed top face down, with the rim up.
- **Outer:** 114.0 x 103.0 x 34.77 mm.
- **Insert holes:** Ø4.5 x 5.0 mm deep, from the rim. There are four, each 3.72 mm in from both outer faces.
- **Inside at the rim:** 103.6 x 91.1 mm, centred on the outer box within 0.05 mm. This is the kit's footprint
  plus about 0.3 mm a side. The walls step inward higher up. The inside ceiling is 31.77 mm above the rim.
- **Port face:** one long (114 mm) face has the DC jack, DisplayPort, 4 x USB-A and Ethernet openings, between
  four pillars, open at the rim. The script measures the openings' span along the face; the plug keep-out uses
  it.
- **The corner posts are too small for Ø6 magnets.** The largest circle that fits inside any post, over the top
  3.3 mm, has a radius of about 3.7 mm. A Ø6.4 pocket anywhere leaves at most 0.5 mm of wall, both to the outside
  and to the post's inner fillet.
- **The case's base** (`Orin_nano_case_bottom (1).3MF`) is a plain 4 mm plate with only the four cover-screw
  holes. The kit sat loose on it, with its bottom level with the cover's rim.

## Design

### The magnet joint

- **Magnets:** 6 x 2 mm N52 discs, eight on the robot (four in the deck, four in the cover).
- **Deck pocket:** Ø6.2, 1.0 deep, so each magnet stands 1.0 mm proud. The magnet is glued in (epoxy), not
  pressed.
- **Cover pocket:** Ø6.4 (the proud magnet slides in with 0.2 mm a side), 3.2 deep. That is 2.0 for the cover's
  magnet, 1.0 for the deck magnet's proud part, and 0.2 for glue.
- **Assembly sets polarity and position.** Glue the four deck magnets all the same way up and let them cure.
  Stand a loose magnet on each one; it flips to attract. Put epoxy in the cover's pockets, lower the cover onto
  the deck, and let it cure. Each cover magnet is now glued in the right way round and touching its deck
  magnet, and the glue takes up the 0.2 mm.
- **The new pocket centres** are at the old insert holes, moved outward if needed so the wall to the post's inner
  fillet is at least 1.2 mm (`CASE_POCKET_WALL`).
- **Ears:** each pocket gets a boss of radius 3.2 + 1.2 mm unioned on, so the outside wall is 1.2 mm too. It runs
  from the rim to 1 mm past the pocket's floor, with a 45° chamfer above it so it prints without support (the
  rim is up in the print). This is my call. The ears stick out about 1–1.5 mm at the corners and leave the kit's
  space untouched.
- **The old insert holes are filled** below the new pocket's floor, so each cover magnet sits on a full floor.
- These walls (1.2 mm) are under the project's `MIN_WALL` (3). That rule is for our parts; the case's own walls
  are about 2 mm.

### The recess

- It is 1.0 mm deep, with the case's inside at the rim as its outline (103.6 x 91.1 mm). Its corners are rounded
  no more than the posts' inner fillets.
- It sits where the case's inside sits once the case is placed.
- The deck under it is 2 mm thick, which is less than `MIN_WALL` (3). The magnet pockets' floors are also 2 mm.
  This is my call, following the user's choice not to thicken the deck; the loads are light.
- **Nothing passes over the recess floor:** no strap, no bolt head, no nut. A strap or head there would lift
  the flat-bottomed kit.
- The kit sits 1 mm lower in the cover than it did on the case's base. The port openings are open at the rim, so
  the plugs still clear.

### The deck's print pose and posts

- The deck prints on its underside, so the recess and pockets face up.
- The four posts (`DECK_POSTS`, Ø`DECK_POST_D` = 10) become **separate printed tubes** in ASA, a new part with a
  count of 4. Their length is the gap from the top plate to the deck's underside.
- Each post's M3 still runs from the deck's top, through the tube and the top plate, into its nut slot under the
  plate. The deck has no counterbore: the deck is only 3 mm thick, and a 3 mm head counterbore would let the head
  clamp the tube instead of the deck. **The head and an M3 washer sit on the deck's top face**, and the screw
  length follows.
- A shallow spigot on each tube's top, in a matching counterbore in the deck's underside, locates the deck. The
  counterbore faces the bed and bridges only 10 mm.
- The deck's other features that face down today (holes, slots, the URT-2s' bolt holes) are checked for the new
  pose. Anything that needs the old pose is changed.

### The layout (body frame: +x forward, +y left), over `deck-electronics`' deck

```
          +y (left)
   ┌──────────────── deck edge, y = 90 ─────────────────┐
   │      [ port plugs: case +y face to the edge ]       │   PDB hangs under the
   │   ┌──────────────────────────────────────────┐      │   deck here, below the
   │   │  Jetson case, 114 x 103, ports at +y      │      │   plugs (fixings on the
   │   │  front (ears included) at DECK_FRONT_X    │      │   left strip, not the
   │   └──────────────────────────────────────────┘      │   recess)
   │     [ URT-2 legs ][ URT-2 arm, stacked over ]        │
   └──────────────── deck edge, y = -90 ────────────────┘
```

- **Case:** lengthwise along x, centred on y = 0, ports at +y. Its outermost point, ears included, is at
  `DECK_FRONT_X` (49). That puts its rear at about x −67.3 (the preview: the ears make the cover
  116.3 x 105.2 mm).
- **Kit:** in the recess, inside the case. `VENDOR["jetson"]` becomes the kit's own box: the recess outline less
  its clearance, and the inside ceiling's height (an estimate, flagged).
- **Port plugs:** a keep-out box from the case's +y face to the deck edge, over the port openings' x span, from
  the deck's top to the case's height. It is checked like the URT-2s' port room.
- **URT-2 stack:** moved out to clear the case by `deck-electronics`' 2 mm side gap, and back if it must clear the
  (42, −80) post. The deck's tab under the arm board's rear bolts follows it. If the stack can't keep the 2 mm
  gap inside the deck's outline, the gap may shrink to what fits. This is reported, not hidden.
- **PDB-XPW:** hangs under the deck, under the left strip below the plug zone, clear of the recess's footprint.
  It sits on its four M3 holes on standoffs, with the screws down from the deck's top (heads on the strip, under
  the plugs' height). Its XT60PW end keeps `PDB_PLUG_ROOM` free for the pack's plug. It must clear the body leads'
  run (`BODY_LEAD_RUN_Z`), the corner legs' risers (x ±40, y ±70), the posts, the horn arms' sweep and the battery
  leads' pass.
- **The Jetson's diode and capacitor:** on the deck behind the case's rear-left corner if they fit clear of the
  plug zone. Otherwise they go under the deck beside the PDB with the capacitor lying down.
- **Deck:** its front part's rear web follows the case's footprint, not the kit's. The Jetson's four M3 holes
  (`JETSON_HOLE_PITCH`) go. A solid band (`DECK_WEB`) runs under the cover's rim, round the recess's edge and
  round each magnet pocket. Windows may stay inside the recess floor.

### Checks and model

- **The case in the model.** When the case file is present and its size and sha256 match, the modified cover is
  a body solid. When it is absent, a box of the cover's outer size stands in, marked as such, as
  `cad.vendor_parts` does for a missing STEP. Constants measured from the mesh are written in `cad/params.py`:
  the outer size, the inside at the rim, the pocket centres, the port face and the openings' span. A test checks
  them against the mesh and skips when it is absent.
- **Airflow:** the air is measured over the cover's top (its fan window), and the cover is exempt for the kit.
- **Mass:** the cover (ASA, slicer-like) plus eight magnets at about 0.4 g each, and the four post tubes. The
  cover's mass is a constant measured from the mesh, used when the file is absent.
- **Re-run:** components don't overlap, body parts only touch, arm keep-out empty, the arm's sweep and stow
  clearances (D5), the URT-2s' port room, the CoM checks, and the wrist camera's USB length to the Jetson.
- **BOM and README:** add eight 6 x 2 N52 magnets, epoxy and four M3 washers, plus the PDB's standoffs. Drop the
  Jetson's four M3s. Rewrite the deck's assembly steps: tubes, deck, magnets, the cover's glue-up, the foam-pad
  note, and the PDB under the deck. Add a vendor row for the case in `cad/vendor/MANIFEST.md`.
- **Test piece:** a small coupon with one deck pocket and one cover pocket, to check the magnet fit before the
  full prints. It goes with the existing test prints.

### Files

- `cad/jetson_case.py` (new): reads `cad/vendor/orin_case/Orin_nano_case_main.3MF` and checks its size and sha256.
  It builds the solid, fills the holes, adds the ears and cuts the pockets. It writes
  `cad/vendor/orin_case/Orin_nano_case_main_magnets.3mf` in the case's own print pose, then hands the cover to
  the model in the body frame. `python -m cad.jetson_case` runs it.
- A new part for the post tubes, in `cad/parts/`.
- `.gitignore`: `cad/vendor/orin_case/`.
- `cad/params.py`, `cad/parts/deck.py`, `cad/body.py`, `cad/checks.py`, `cad/build.py`, `cad/mass_report.py`,
  `cad/README.md`, `cad/vendor/MANIFEST.md`, and the tests that follow them.

## Left to the builder

- How the mesh becomes a solid (OCC sewing through build123d, or another route), as long as the result is a valid
  closed solid and is unchanged outside the edited regions.
- The exact pocket centres, ear shapes and recess corner radii, within the rules above.
- Where exactly the URT-2 stack, the PDB, the diode and capacitor, and the deck's tab land, within the rules
  above.
- The post tubes' spigot size and the M3 screw lengths.
