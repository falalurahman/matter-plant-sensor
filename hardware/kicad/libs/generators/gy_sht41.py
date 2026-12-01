"""GY-SHT41 temperature/humidity breakout (TENSTAR, purple, AliExpress)
-> STEP model + footprint.

Outputs:
  ../3dmodels/GY-SHT41.step
  ../footprints/Sensor_Custom.pretty/GY-SHT41.kicad_mod

Footprint frame (KiCad, Y down): origin = pad 1 (VIN). Pads run along +X
(VIN, GND, SCL, SDA, matching the Sensor_Custom:SHT41_Module symbol) and the
module body extends along -Y, away from the header. The module stands on a
2.54 mm male header: the header spacer sits on the main PCB with the module
on top.

Dimensions are estimated from the product photos (no drawing is published) --
measure the real board, adjust the constants below, then run:
    python3 gy_sht41.py
"""

from common import BLACK, BLUE, GOLD, TAN, WHITE, Color, Footprint, Model

NAME = "GY-SHT41"
PIN_NAMES = ["VIN", "GND", "SCL", "SDA"]
PURPLE = Color(0.42, 0.12, 0.55)

# ---- Dimensions (mm) ------------------------------------------------------
PITCH = 2.54
PCB_W = 12.7          # along the header (X)
PCB_L = 13.0          # away from the header (Y)
PCB_T = 1.6
PIN_TO_EDGE = 1.4     # pin centre to the header-side board edge
HOLE_D = 3.0          # single mounting hole, far corner on the VIN side
HOLE_FROM_SIDE = 2.6  # hole centre to the VIN-side edge
HOLE_FROM_END = 2.6   # hole centre to the far edge
HEADER_H = 2.5
PIN_SQ = 0.64
PIN_BELOW = 3.0
PIN_ABOVE_MODULE = 1.5

PAD_SIZE = 1.7
PAD_DRILL = 1.0

# Ventilation holes under the module (footprint coordinates, see below)
VENT_D = 1.6
VENT_COLS = [-0.9, 1.6, 4.1, 6.6, 9.1]
VENT_ROWS = [-10.0, -7.5, -5.0, -2.6]
VENTS = [(x, y) for y in VENT_ROWS for x in VENT_COLS]
VENT_AREA_Y1 = -1.4      # no-copper-pour area ends just above the header pads

# ---- Derived (footprint coordinates) --------------------------------------
n = len(PIN_NAMES)
cx = (n - 1) * PITCH / 2
x0, x1 = cx - PCB_W / 2, cx + PCB_W / 2
y1 = PIN_TO_EDGE                  # header-side edge
y0 = y1 - PCB_L                   # far edge
cy = (y0 + y1) / 2
hole = (x0 + HOLE_FROM_SIDE, y0 + HOLE_FROM_END)
sensor = (x1 - 3.8, y0 + 3.0)     # SHT41 (DFN 1.5 x 1.5) near the far corner
z_pcb, z_top = HEADER_H, HEADER_H + PCB_T


def build_model():
    m = Model(NAME)
    pcb = m.box(cx, cy, z_pcb, PCB_W, PCB_L, PCB_T)
    pcb -= m.cyl(*hole, z_pcb - 0.5, HOLE_D, PCB_T + 1)
    for i in range(n):
        pcb -= m.cyl(i * PITCH, 0, z_pcb - 0.5, 1.0, PCB_T + 1)
    m.add(pcb, PURPLE, "PCB")

    for i in range(n):
        m.ring(i * PITCH, 0, z_top, 1.7, 1.0, f"Pad{i + 1}")
    m.ring(*hole, z_top, HOLE_D + 1.0, HOLE_D, "MountPad")

    m.add(m.box(cx, 0, 0, n * PITCH, PITCH, HEADER_H), BLACK, "Header")
    pin_len = PIN_BELOW + z_top + PIN_ABOVE_MODULE
    for i in range(n):
        m.add(m.box(i * PITCH, 0, -PIN_BELOW, PIN_SQ, PIN_SQ, pin_len), GOLD, f"Pin{i + 1}")

    # SHT41: grey DFN body with the white sensing membrane window
    m.add(m.box(*sensor, z_top, 1.5, 1.5, 0.5), BLACK, "SHT41")
    m.add(m.box(*sensor, z_top + 0.5, 0.6, 0.6, 0.02), WHITE, "SHT41_window")
    for x, y, col, label in [
        (cx - 1.2, cy + 1.2, TAN, "C1"),
        (cx + 0.6, cy + 1.2, BLACK, "R1"),
        (cx + 2.4, cy + 1.2, BLACK, "R2"),
    ]:
        m.passive_0603(x, y, z_top, col, label)
    m.export()


def build_footprint():
    fp = Footprint(
        NAME,
        "GY-SHT41 temperature and humidity sensor module, 4-pin 2.54 mm header",
        "SHT41 SHT4x humidity temperature sensor module")
    fp.text("Reference", "REF**", cx, y0 - 1.5, "F.SilkS")
    fp.text("Value", NAME, cx, y1 + 1.5, "F.Fab")
    fp.text("user", "${REFERENCE}", cx, cy - 1.5, "F.Fab", size=0.8)
    fp.outline(x0, y0, x1, y1)
    for i, name in enumerate(PIN_NAMES):
        fp.tht_pad(i + 1, i * PITCH, 0, PAD_SIZE, PAD_DRILL, "rect" if i == 0 else "circle")
        fp.text("user", name, i * PITCH, -1.6, "F.Fab", size=0.6)
    fp.circle(*hole, HOLE_D / 2, "F.Fab", 0.1)
    fp.rect(sensor[0] - 0.75, sensor[1] - 0.75, sensor[0] + 0.75, sensor[1] + 0.75, "F.Fab", 0.1)
    # Thermal isolation for better temperature readings: ventilation holes
    # under the module body, and no copper planes there (planes carry heat
    # from the ESP32 and regulator into the sensor area).
    for vx, vy in VENTS:
        fp.npth(vx, vy, VENT_D)
    fp.no_pour_area(x0, y0, x1, VENT_AREA_Y1)
    fp.write()


if __name__ == "__main__":
    build_model()
    build_footprint()
