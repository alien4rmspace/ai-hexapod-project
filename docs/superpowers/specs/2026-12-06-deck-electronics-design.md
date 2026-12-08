# The deck carries what the parts sheet buys

2026-12-06. A short design: the electronics deck's parts, brought in line with the parts sheet
("Trash Picking Hexapod", Parts & Cost and Software tabs).

## Why

The deck was laid out from the first CAD brief (2026-11-24), which listed an ESP32, servo and Jetson buck
converters, a Waveshare servo adapter and a kill switch. The parts sheet, the build's real shopping list, has none
of them:

- The Jetson drives both servo buses itself, over two Feetech FE-URT-2 USB adapters (Software tab: Feetech SDK and
  pyserial on the Jetson). Nothing needs an ESP32. The IMU talks I2C to the Jetson's 40-pin header.
- No bucks: a Matek PDB-XPW power board feeds the left legs, the right legs, the arm and the Jetson straight from the
  pack (12.0 to 13.8 V; the Jetson's barrel jack takes 9 to 20 V). Its 5 V BEC powers the sensors. The Jetson's feed
  runs through an XL0401 ideal diode and a 1000 uF capacitor, which hold it up when the servos dip the pack.
- No kill switch (the user, 2026-12-06): the robot is switched on and off at the XT60 with its anti-spark module.

## Goals

- Out of the CAD: the ESP32, both bucks, the Waveshare adapter and its reserved twin, the kill switch, and the
  printed kill switch cradle.
- In: the two URT-2s (legs, arm), the PDB-XPW, and the diode with its capacitor, at their listed sizes and masses,
  in the masses, the BOM and the checks.
- The deck's rear part, over the battery bay, comes off: it was there for the Jetson's buck and the kill switch, and
  its 89 mm overhang was never analysed.

## Non-goals

- Lowering the deck. Its height keeps room for M3 heads under it over the pack: the URT-2 bolts' heads now use it.
  Lowering it would move the leads, the post screws and the arm's clearances: its own change if wanted.
- The servo-power splices or hubs (PDB power plus URT-2 data into each leg chain), the servo groups' capacitors,
  the 5 V line's capacitor, the anti-spark module and the USB cables. The README lists them; the CAD doesn't place
  them.
- Moving the battery leads' pass in the top plate.

## Approaches (the user picked B)

- A. Both URT-2s flat, one each side of the Jetson; the PDB and diode on a trimmed rear part. Easy plugging, but the
  deck keeps an unanalysed overhang over the bay.
- **B. Stacked:** the arm's URT-2 steps up over the legs' board on spacers, the PDB and diode take the servo buck's
  side, and the deck's rear part comes off. Smaller, lighter deck; four printed spacers.

## The design

Sizes (listings; flagged as such in `VENDOR`):

| Part | Size (mm) | Mass (g) | Holes | Source |
|---|---|---|---|---|
| FE-URT-2 | 55.8 x 36.6 x 11.5 | 12.5 | M3, 48.8 x 28.8 | Evelta listing |
| PDB-XPW with its XT60PW | 58 x 36 x 10.5 | 11 | M3, 30.5 x 30.5 | GetFPV, Flymod |
| XL0401 + 1000 uF cap | box about 28 x 13 x 25, cap standing | 8 | none | estimate (Weight tab: 5 to 10 g) |

- **Legs' URT-2** where the Waveshare is: right of the Jetson (-y), 2 mm off it, its port end forward by the lead
  notch, clear of the notch by MIN_WALL. It lies on the deck.
- **Arm's URT-2** stacked over it, one hole pitch (48.8 mm) back, so its two front holes sit over the legs' board's
  two back holes and the boards share those two bolts. (A 20 mm step, as the old reserved box had, lines up no
  holes.) The legs' board's ports stay open ahead of the arm's board.
- **Four printed spacers** (ASA): two between the boards at the shared holes, two from the deck under the arm
  board's back holes. 6 mm across: they only carry a 12.5 g board.
- **Bolts:** M3 up from under the deck, heads under it (in the head room the deck height keeps), nuts on top of the
  boards. Four through the legs' board (two of them through the stack), two through the arm board's back holes.
- **Deck:** the front part only, from the web behind the Jetson forward, plus a tab on the right under the arm
  board's back bolts (to about x -66). Holes for the six bolts; no kill cradle holes or strap slots.
- **PDB** left of the Jetson (+y), 2 mm off it, where the servo buck was, its XT60PW end forward; strapped down as
  the old boards were (its underside's parts are unknown). The pack's lead comes up the battery leads' pass.
- **Diode and capacitor** strapped beside the PDB.
- **Checks:** the ESP32, kill switch and bucks' rows go; the ports-room row covers both URT-2s; the airflow row keeps
  the air over the Jetson. The COMPONENT_POS rules follow the new parts.
- **Mass:** about 149 g off (ESP32 10, Waveshare 20, bucks 60 and 25, kill switch 20, cradle 14) and 44 g on, plus
  the deck's lost rear part; `mass_properties.json`, the URDF and the sim follow.
- **README and decisions:** the parts, BOM, assembly and electronics sections; the power on/off steps become
  plugging and unplugging the XT60; a decisions entry.

## Left to the builder

- Exact x positions of the PDB and the diode box, within the checks.
- The spacers' heights from the stack: the lower board's PCB top to the upper's underside, and the deck to the
  upper's underside, with ADAPTER_STACK_GAP between the boards' envelopes.
- Port positions on the URT-2 stay an estimate, as the Waveshare's were.
