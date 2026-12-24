# Puck case

![assembled](render.svg) ![section](render_section.svg) ![open](render_open.svg)

Round roof puck for the SpeedyBee F405 Mini, the Matek M10Q-5883 GNSS and one
Li-ion cell, held to the car roof by magnets. About 73 x 85 mm and 51 mm
tall (set by the 18650's diameter).

Three prints:

| Part | What it holds | Print |
| --- | --- | --- |
| `puck_case` (base) | 18650 lying diagonally on the floor, DC-DC and XT30 in the triangles beside it, magnets underneath, BMS USB-C opening, switch, vent, O-ring groove, 4 M3 inserts | upright, floor on the bed |
| `puck_case_tray` | FC on four M2 standoffs, BMS (TP4056 + DW01, HW-373) between rails with its USB-C at the -x flat; rests on four ledges, located by two pegs in edge notches, held by two M2 screws | flat, standoffs up |
| `puck_case_fittest_rim` | fit test: the base's top 18 mm (rim, groove, insert bosses, charging port) | print with the lid first: inserts, O-ring, skirt fit, screws |
| `puck_case_tpu_gasket` | TPU lid gasket, 2.0 x 2.0 mm, replaces the O-ring cord | TPU 95A, flat |
| `puck_case_tpu_usb_plug` | TPU stopper for the charging port, flange and pull tab with a lanyard hole | TPU 95A, flange down |
| `puck_case_tpu_pad` | TPU roof pad, 0.6 mm, taped under the base: protects the paint, grips better sideways (costs a little magnet pull) | TPU 95A, flat |
| `puck_case_lid` | GPS (20 x 20 x 12.4 incl. connector) between four corner posts right under a 1.6 mm flat top skin; the cable can leave any side | upside down, top on the bed |

- The FC and charger go in on the tray, from the top, past the rim and the
  insert bosses (checked).
- The seal is a 2 mm O-ring cord (NBR, cut to length and glued into a ring)
  in the rim's groove; the same groove takes a printed TPU gasket later.
  The screws are outside the seal ring.
- The BMS's USB-C is the only port through the wall (charging); it is sized
  for the cable's overmold and takes a silicone USB-C dust plug while
  driving. The FC's USB stays inside, behind the lid (`FC_PORT` opens it).
- No vent for now (`VENT`): the barometer reads the air inside the sealed case.
  A membrane vent plug (ePTFE) on the -x flat can be switched on later.
- Nothing metal above the GPS: keep the top flat and unpainted.
- The FC keeps its silicone grommets (damping balls): they isolate engine and
  road vibration from the IMU; the small play is absorbed by the mounting
  offset the fusion estimates anyway.

Frame: z up from the bottom of the base, +x toward the FC's USB-C. Every
outline is the same circle-with-two-flats shape offset in or out
(`profile(d)`), so walls, rim and groove stay parallel.

## Build

The model uses [build123d](https://github.com/gumyr/build123d) through
`cadlib` from [nemanjan00/cad](https://github.com/nemanjan00/cad) (pinned in
`requirements.in`; versions constrained to that repo's lock, see
`constraints.txt`). Python 3.13:

```sh
cd case
uv venv --python 3.13 .venv
uv pip install --python .venv/bin/python -r requirements.txt
.venv/bin/python puck_case.py --no-show            # check + export to build/
.venv/bin/python puck_case.py --no-show --render   # also redo the README renders
```

`check()` fails the build if any component's keep-out box hits a printed
part or another component, if two prints overlap, or if the FC or charger
can't be lowered in past the rim and bosses.

## Parameters

All at the top of `puck_case.py`. The ones that matter most:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `R0`, `F0` | 40, 34 | inner wall radius and flats (x = ±F0) |
| `WALL` | 2.4 | wall thickness |
| `CELL_D`, `CELL_L`, `CELL_END` | 18.6, 67, 3 | 18650 with welded tabs, plus room for the wire bends at each end |
| `CELL_ANGLE`, `CELL_OFFSET` | 45°, 1.5 | the cell's direction and sideways shift in the bay |
| `BAY_MARGIN` | 4.0 | free height in the battery bay over the cell (wires, leads) |
| `STEPUP` | 25 x 18 (1.5 mm PCB + 4 parts) | DC-DC keep-out, parallel to the cell |
| `XT30` | 16 x 10 x 5.2 | mated XT30 keep-out, on the other side of the cell |
| `FC_PORT` | off | open the FC's USB-C through the +x flat too |
| `CHG`, `CHG_PARTS` | 26 x 17.2 x 1.0, 4.0 | charger board and parts height |
| `FC_HEIGHT`, `FC_BELOW`, `STANDOFF` | 8.5 (measured, grommets on), 2.0, 1.5 | FC block resting on the standoffs, PCB 2 mm up |
| `FC_USB_Y`, `FC_USB_Z` | 0, 1.6 | FC USB-C position on its edge |
| `MAGNET` | 17 x 7 x 5 (measured) | block magnets (4) in pockets open from inside over a 0.8 mm skin, held by crush ribs |
| `SWITCH_*` | body 10.5 x 5.8, ears 20, window 6.26, knob 3 x 5 (measured) | slide switch on the inside of the -x flat, M2 into the wall pad |
| `VENT` | off | membrane vent hole (`VENT_D` 6.2 for M6) |
| `SCREW_MODE` | insert | `insert`: M3 heat-set inserts; `tap`: M3 cut into a 2.5 mm pilot |
| `INSERT` | M3-0.5-H6-D5 (AE-SamZhihui) | the owner's AliExpress "M3*6*5" inserts: 6 long, 5 OD |
| `GROOVE_*` | 2.2 wide, 1.5 deep | O-ring groove |

## Hardware

- 4x M3 x 12 socket head (ISO 4762) + 4x M3 x 6 x 5 heat-set insert (AliExpress)
- 4x self-tapping ~2 mm screws (for plastic) through the FC's grommets into its standoffs (used on the first build; M2 machine screws had too little thread), 2x M2 x 6 tray to ledges, 2x M2 x 4 switch
  ears (self-tapping in 1.6 mm pilots)
- 2 mm O-ring cord (about 260 mm for the groove), or a TPU gasket
- 4 block magnets 17 x 7 x 5, pressed into their pockets from inside before the battery (no glue needed: the 0.8 mm skin under them carries the load), membrane vent plug, switch, silicone USB-C dust plug(s)
- Optional: a small O-ring under each M3 head

## Print settings

PETG HF (or ASA), 0.4 mm nozzle, 0.2 mm layers, 4 walls, 25-30% infill. No
supports: rim, bosses and ledges have 45° undersides; port tops are short
bridges. Not PLA for use: a roof in summer softens it.

## Status

- [x] Model: base, tray, lid; fit checks pass with the default components
- [x] Magnets measured: 17 x 7 x 5 blocks
- [x] Battery: one 18650 with welded tabs to an XT30, diagonal on the floor
- [x] Switch measured (slide switch with M2 ears)
- [ ] MEASURE: cell length with tabs, XT30 pair, switch depth with lugs, step-up height, HW-373 board, switch, vent
      thread, FC underside/topside part heights, FC USB-C position
- [ ] Cradle or strap so the cell can't shift (not modelled yet)
- [x] Printed `puck_case_fittest_rim` + `puck_case_lid` (PETG, 2026-12-24): inserts OK, lid closes; some stringing under the bosses (inside, cosmetic)
- [x] First full assembly (2026-12-24): everything fits and works closed (WiFi through the lid -58 dBm, all sensors up); the only change was 3 mm more room in the battery bay (`BAY_MARGIN`), base reprint only
- [ ] Seal check (gasket/O-ring) and a drive on the roof
- [x] TPU parts modelled: gasket, charging port plug, roof pad
- [ ] Print the TPU parts and check: gasket squeeze, plug press fit, pad grip
