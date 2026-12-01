"""Capacitive soil moisture probe (HW-390 v2.0, black PCB, JST XH 2.50 mm
3-pin connector: GND, VCC, AOUT) -> STEP, for enclosure design. Not used on the KiCad board;
the board only carries the matching JST XH socket (U5).

Frame: origin = centre of the probe's top (connector-end) edge on the bottom
face of the PCB. The probe extends along -Y towards the pointed tip, with
components on the +Z face.

Typical dimensions -- measure the real probe, adjust, then run:
    python3 gen_probe.py
"""

from pathlib import Path

from build123d import (
    Box, Color, Compound, Cylinder, Polygon, Pos, export_step, extrude,
)

# ---- Dimensions (mm) ------------------------------------------------------
LENGTH = 98.0          # top edge to tip
WIDTH = 23.0
PCB_T = 1.6
TIP_LEN = 10.0         # length of the tapered tip
ELECTRONICS_LEN = 22.0 # component area at the top end (no-go zone for soil)
LINE_FROM_TOP = 22.5   # white "fill line" / max insertion depth marker
HOLE_D = 3.0           # mounting hole near the top corner
CONN_FROM_TOP = 3.5    # connector centre to top edge

BLACK = Color(0.07, 0.07, 0.07)
DARK = Color(0.15, 0.15, 0.15)
WHITE = Color(0.92, 0.92, 0.88)
GOLD = Color(0.83, 0.69, 0.22)
TAN = Color(0.75, 0.62, 0.45)


def box_at(x, y, z_bottom, sx, sy, sz):
    return Pos(x, y, z_bottom + sz / 2) * Box(sx, sy, sz)


parts = []


def add(shape, color, label):
    shape.color, shape.label = color, label
    parts.append(shape)


# PCB outline: rectangle with a pointed tip
w = WIDTH / 2
outline = Polygon(
    # counter-clockwise, so the face normal (and the extrusion) points +Z
    (-w, 0), (-w, -(LENGTH - TIP_LEN)), (0, -LENGTH), (w, -(LENGTH - TIP_LEN)), (w, 0),
    align=None,
)
pcb = extrude(outline, PCB_T)
pcb -= Pos(-w + 3.0, -3.0, PCB_T / 2) * Cylinder(HOLE_D / 2, PCB_T + 1)
add(pcb, BLACK, "PCB")

z = PCB_T
# JST XH vertical socket (B3B-XH-A): 9.9 x 5.75 x 7.0, white
add(box_at(0, -CONN_FROM_TOP, z, 9.9, 5.75, 7.0), WHITE, "JST_XH_3P")
# TLC555 timer (SOIC-8) and 3.3 V regulator (SOT-23)
add(box_at(-3.0, -11.0, z, 4.9, 3.9, 1.5), DARK, "TLC555")
add(box_at(5.5, -11.0, z, 2.9, 1.3, 1.0), DARK, "LDO")
for i, (x, y) in enumerate([(-6.5, -15.5), (-3.0, -15.5), (0.5, -15.5), (4.0, -15.5), (7.0, -15.5)]):
    add(box_at(x, y, z, 1.6, 0.8, 0.5), TAN if i % 2 else DARK, f"Passive{i + 1}")
# Insertion-depth marker line (silkscreen)
add(box_at(0, -LINE_FROM_TOP, z, WIDTH - 2.0, 0.4, 0.02), WHITE, "Depth_line")

model = Compound(children=parts, label="Capacitive_Soil_Probe")
out = Path(__file__).with_name("Capacitive_Soil_Probe.step")
export_step(model, str(out))
bb = model.bounding_box()
print(f"wrote {out}")
print(f"  bbox X {bb.min.X:.2f}..{bb.max.X:.2f}  Y {bb.min.Y:.2f}..{bb.max.Y:.2f}"
      f"  Z {bb.min.Z:.2f}..{bb.max.Z:.2f}")
