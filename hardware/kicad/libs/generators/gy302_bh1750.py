"""GY-302 BH1750 light-sensor breakout (AliExpress) -> STEP model + footprint.

Outputs:
  ../3dmodels/GY-302_BH1750.step                   (flat, on a straight header)
  ../footprints/Sensor_Custom.pretty/GY-302_BH1750.kicad_mod
  ../3dmodels/GY-302_BH1750_Vertical.step          (hanging, right-angle header)
  ../footprints/Sensor_Custom.pretty/GY-302_BH1750_Vertical.kicad_mod

Footprint frame (KiCad, Y down): origin = pad 1 (VCC). Pads run along +X
(VCC, GND, SCL, SDA, ADDR, matching the Sensor_Custom:BH1750_Module symbol)
and the module body extends along +Y. The module stands on a 2.54 mm male
header: the header spacer sits on the main PCB with the module on top.

All dimensions are typical GY-302 values -- measure the real board, adjust the
constants below, then run:  python3 gy302_bh1750.py
"""

from common import BLACK, BLUE, GOLD, TAN, Footprint, Model

NAME = "GY-302_BH1750"
PIN_NAMES = ["VCC", "GND", "SCL", "SDA", "ADDR"]

# ---- Dimensions (mm) ------------------------------------------------------
PITCH = 2.54
PCB_W = 13.9          # along the header (X)
PCB_L = 18.5          # away from the header (Y)
PCB_T = 1.6
PIN_TO_EDGE = 1.4     # pin centre to the header-side board edge
HOLE_D = 3.0          # mounting holes at the far end
HOLE_FROM_END = 2.6
HOLE_SPACING = 8.9
HEADER_H = 2.5        # header spacer height
PIN_SQ = 0.64
PIN_BELOW = 3.0
PIN_ABOVE_MODULE = 1.5

PAD_SIZE = 1.7        # footprint pads
PAD_DRILL = 1.0

# ---- Derived (footprint coordinates) --------------------------------------
n = len(PIN_NAMES)
cx = (n - 1) * PITCH / 2
x0, x1 = cx - PCB_W / 2, cx + PCB_W / 2
y0, y1 = -PIN_TO_EDGE, PCB_L - PIN_TO_EDGE
cy = (y0 + y1) / 2
hole_y = y1 - HOLE_FROM_END
hole_xs = (cx - HOLE_SPACING / 2, cx + HOLE_SPACING / 2)
z_pcb, z_top = HEADER_H, HEADER_H + PCB_T


def add_module(m, z_bottom):
    """The GY-302 board and its parts, PCB bottom at z_bottom, header holes on
    footprint y=0, body extending to +y (footprint coordinates)."""
    zt = z_bottom + PCB_T
    pcb = m.box(cx, cy, z_bottom, PCB_W, PCB_L, PCB_T)
    for hx in hole_xs:
        pcb -= m.cyl(hx, hole_y, z_bottom - 0.5, HOLE_D, PCB_T + 1)
    for i in range(n):
        pcb -= m.cyl(i * PITCH, 0, z_bottom - 0.5, 1.0, PCB_T + 1)
    m.add(pcb, BLUE, "PCB")
    for i in range(n):
        m.ring(i * PITCH, 0, zt, 1.7, 1.0, f"Pad{i + 1}")
    for k, hx in enumerate(hole_xs):
        m.ring(hx, hole_y, zt, HOLE_D + 1.2, HOLE_D, f"MountPad{k + 1}")
    m.add(m.box(cx, cy, zt, 3.0, 1.6, 0.7), BLACK, "BH1750FVI")      # WSOF6I
    m.add(m.box(cx - 3.2, 4.0, zt, 2.9, 1.3, 1.0), BLACK, "LDO")     # SOT-23
    for x, y, col, label in [
        (cx + 3.2, 4.0, TAN, "C1"), (cx + 3.2, 5.6, TAN, "C2"),
        (cx - 3.6, 7.0, BLACK, "R1"), (cx - 3.6, 8.6, BLACK, "R2"),
        (cx + 3.6, 7.0, BLACK, "R3"), (cx + 3.6, 8.6, BLACK, "R4"),
    ]:
        m.passive_0603(x, y, zt, col, label)


def build_model():
    m = Model(NAME)
    add_module(m, z_pcb)
    m.add(m.box(cx, 0, 0, n * PITCH, PITCH, HEADER_H), BLACK, "Header")
    pin_len = PIN_BELOW + z_top + PIN_ABOVE_MODULE
    for i in range(n):
        m.add(m.box(i * PITCH, 0, -PIN_BELOW, PIN_SQ, PIN_SQ, pin_len), GOLD, f"Pin{i + 1}")
    m.export()


def build_footprint():
    fp = Footprint(
        NAME,
        "GY-302 BH1750 ambient light sensor module, 5-pin 2.54 mm header",
        "BH1750 GY-302 light sensor module")
    fp.text("Reference", "REF**", cx, y0 - 1.5, "F.SilkS")
    fp.text("Value", NAME, cx, y1 + 1.5, "F.Fab")
    fp.text("user", "${REFERENCE}", cx, cy, "F.Fab")
    fp.outline(x0, y0, x1, y1)
    for i, name in enumerate(PIN_NAMES):
        fp.tht_pad(i + 1, i * PITCH, 0, PAD_SIZE, PAD_DRILL, "rect" if i == 0 else "circle")
        fp.text("user", name, i * PITCH, 1.6, "F.Fab", size=0.6)
    # Mounting holes of the module (above the board) and the light sensor
    for hx in hole_xs:
        fp.circle(hx, hole_y, HOLE_D / 2, "F.Fab", 0.1)
    fp.rect(cx - 1.5, cy - 0.8, cx + 1.5, cy + 0.8, "F.Fab", 0.1)
    fp.write()


# ---- Vertical variant: module hanging from a right-angle header ----------
# The header's vertical legs go through the main PCB; its horizontal legs point
# outwards (footprint -y, past the board edge) and the module slides onto
# them. The module is turned 180 degrees in its own plane so its body hangs
# DOWN alongside the board edge -- within the depth of the board and the
# battery holder on the back -- while its component side (and the light
# sensor) still faces outwards. That rotation reverses the pin order seen by
# the header, so the pads run from pin 1 at the origin towards -X.
NAME_V = "GY-302_BH1750_Vertical"
RA_BODY_Y0, RA_BODY_Y1 = 1.5, 4.04      # header plastic, distance from the pads
RA_PIN_Z = 1.27                          # height of the horizontal pin row
MOD_GAP = 0.3                            # module back face to header plastic
MOD_Y0 = RA_BODY_Y1 + MOD_GAP            # module back face, distance from the pads
MOD_Y1 = MOD_Y0 + PCB_T
VX = [-i * PITCH for i in range(n)]      # pad x positions, pin 1 first
vcx = -cx                                # centre of the pin row / module


def build_vertical_model():
    from build123d import Box, Pos, Rot
    flat = Model("tmp")
    add_module(flat, 0.0)
    m = Model(NAME_V)
    # stand the module up (component side outwards), then turn it 180 degrees
    # in its own plane so the body hangs down; pin 1 stays at x = 0
    place = Pos(0, MOD_Y0, RA_PIN_Z) * Rot(Y=180) * Rot(X=-90)
    for part in flat.parts:
        m.add(place * part, part.color, part.label)
    # right-angle header (model +y = footprint -y = outwards)
    w = n * PITCH
    m.add(Pos(vcx, (RA_BODY_Y0 + RA_BODY_Y1) / 2, PITCH / 2) * Box(w, RA_BODY_Y1 - RA_BODY_Y0, PITCH),
          BLACK, "Header")
    tip = MOD_Y1 + 1.0
    for i, x in enumerate(VX):
        h = PIN_BELOW + RA_PIN_Z + PIN_SQ / 2
        m.add(Pos(x, 0, -PIN_BELOW + h / 2) * Box(PIN_SQ, PIN_SQ, h), GOLD, f"PinV{i + 1}")
        m.add(Pos(x, (tip - PIN_SQ / 2) / 2, RA_PIN_Z) * Box(PIN_SQ, tip + PIN_SQ / 2, PIN_SQ),
              GOLD, f"PinH{i + 1}")
    m.export()


def build_vertical_footprint():
    fp = Footprint(
        NAME_V,
        "GY-302 BH1750 ambient light sensor module on a 5-pin 2.54 mm right-angle "
        "header, standing perpendicular to the board past its edge, body hanging "
        "towards the back, sensor facing outwards (-Y); pins run from 1 towards -X",
        "BH1750 GY-302 light sensor module vertical right angle")
    fp.text("Reference", "REF**", vcx, 2.7, "F.SilkS")
    fp.text("Value", NAME_V, vcx, 4.0, "F.Fab")
    fp.text("user", "${REFERENCE}", vcx, -(RA_BODY_Y0 + RA_BODY_Y1) / 2, "F.Fab", size=0.8)
    for i, (x, name) in enumerate(zip(VX, PIN_NAMES)):
        fp.tht_pad(i + 1, x, 0, PAD_SIZE, PAD_DRILL, "rect" if i == 0 else "circle")
        fp.text("user", name, x, 1.6, "F.Fab", size=0.6)
    hx0, hx1 = VX[-1] - PITCH / 2, PITCH / 2
    fp.rect(hx0, -RA_BODY_Y1, hx1, -RA_BODY_Y0, "F.SilkS", 0.12)       # header plastic
    fp.rect(hx0, -RA_BODY_Y1, hx1, -RA_BODY_Y0, "F.Fab", 0.1)
    mx0, mx1 = vcx - PCB_W / 2, vcx + PCB_W / 2
    fp.rect(mx0, -MOD_Y1, mx1, -MOD_Y0, "F.Fab", 0.1)                  # module, edge-on
    fp.line(1.6, 1.0, 1.6, -1.0, "F.SilkS", 0.12)                      # pin 1 mark
    m = 0.25
    fp.rect(min(mx0, hx0) - m, -MOD_Y1 - m, max(mx1, hx1) + m, PAD_SIZE / 2 + m, "F.CrtYd", 0.05)
    fp.write()

if __name__ == "__main__":
    build_model()
    build_footprint()
    build_vertical_model()
    build_vertical_footprint()
