# PCB build scripts

These scripts generate `hardware/kicad/matter-plant-sensor.kicad_pcb` from the schematic:
- placement
- autorouting
- GND planes
- DRC

Footprints and 3D models come from `hardware/kicad/libs/generators/`.

## Rebuild the board

```bash
hardware/scripts/route_all.sh
```

**This overwrites the board file.** Placement and routing are regenerated from scratch, so manual edits made in KiCad are lost. Commit first. To try a change without touching the repo, pass a copy of the project folder:

```bash
cp -R hardware/kicad /tmp/pcb-try && hardware/scripts/route_all.sh /tmp/pcb-try
```

### Requirements

- KiCad 9. The script uses the macOS app paths by default; set `KICAD_CLI` and `KICAD_PY` to override them.
- The native Freerouting CLI on `PATH` (`brew install freerouting`). It doesn't need Java.

### Environment knobs

| Variable | Default | Effect |
|---|---|---|
| `BCOST` | `3.0` | Cost of routing on the bottom layer. A higher value keeps signals on top, so the bottom GND plane stays solid. |
| `PASSES` | `100` | Maximum Freerouting passes. |
| `KEEP=1` | off | Keeps the work directory with the DSN, SES and logs. |

Freerouting is multi-threaded, so two runs can produce slightly different routing. Check the DRC summary at the end of each run.

## Pipeline

| Step | Script | What it does |
|---|---|---|
| 1 | `kicad-cli sch export netlist` | Exports the netlist from the schematic. |
| 2 | `audit.py` | Checks that every part has a footprint, that pins match pads, and that a 3D model exists. |
| 3 | `build_board.py` | Draws the outline, places parts and mounting holes, assigns nets, and adds the antenna and edge keep-outs and JLCPCB settings. |
| 4 | Specctra DSN export and edit | Removes GND from routing and makes the bottom layer expensive. |
| 5 | `freerouting` | Autoroutes the board. |
| 6 | `route_finish.py` | Imports the routes, pours GND on both layers, adds stitching vias on a 5 mm grid, and fills the zones. |
| 7 | `stitch_islands.py` | Ties isolated plane pieces to the main GND with a via. |
| 8 | `fix_gnd.py` | Gives the switch and ESP32 GND pads solid connections. With `REF:PAD` arguments it also adds a GND via beside each listed pad. |
| 9 | `layerstats.py` | Reports track length per layer and the number of plane pieces. |
| 10 | `kicad-cli pcb drc` | Runs DRC with a schematic parity check. |

## Track widths

| Net | Width | Set by |
|---|---|---|
| Battery to charger (`Net-(BT1-+)`, `Net-(BT1--)`) | 2 mm | Laid by hand and locked in `build_board.py`. The - track splits into four parallel 0.5 mm necks between the ESP32 pins. |
| Battery, USB and 3.3 V | 0.8 mm | `Power` net class |
| Sensor supply (`/SWITCHED_VCC`, `/SWITCHED_GND`) | 0.4 mm | `Switched` net class |
| Signals | 0.3 mm | `Default` net class |

When Freerouting can't fit a track, it can silently thin it to 0.15 mm. `hardware/kicad/matter-plant-sensor.kicad_dru` makes DRC fail if that happens to a power track. If it does, change the layout or the net class. Don't relax the rule.

## Where to change the layout

The tunable values live in `build_board.py`:

| What | Where |
|---|---|
| Board size | `BX0`, `BY0`, `BX1`, `BY1` and the `DY` shift |
| Part positions and rotations | `PLACE` |
| Reference text positions | `REF_TEXT` |
| Mounting holes | `MOUNTING_HOLES` |
| ESP32 antenna keep-out | `KO` |
| Thermal slot between the SHT41 and the ESP32 | `SLOT_ENABLED`. It is off because routing fails with it on. |

When a module's measured dimensions change:
1. Edit its generator in `hardware/kicad/libs/generators/`.
2. Run it.
3. Run `route_all.sh`.
