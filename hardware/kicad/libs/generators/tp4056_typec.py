"""USB-C TP4056 Li-ion charger board with protection (TP4056 + DW01A +
FS8205A), as sold on AliExpress -> STEP model + footprint.

Outputs:
  ../3dmodels/TP4056_TypeC_Protected.step
  ../footprints/Sensor_Custom.pretty/TP4056_TypeC_Protected.kicad_mod

Footprint frame (KiCad, Y down): origin = pad 1 (IN+). The USB-C end is at
-X, the battery/output pads at +X. The module stands 2.5 mm above the main
PCB on a single header pin through each pad (plastic spacer underneath), so
the 18650 holder's + pin solder joint fits under it.

Pad numbers follow the Sensor_Custom:TP4056_Module symbol:
  1 IN+   2 IN-   3 B+   4 B-   5 OUT+   6 OUT-

All dimensions are typical values for this board -- measure the real one,
adjust the constants below, then run:  python3 tp4056_typec.py
"""

from common import BLACK, BLUE, GOLD, GREEN, GREY, RED, STEEL, TAN, WHITE, Footprint, Model

NAME = "TP4056_TypeC_Protected"

# ---- Dimensions (mm) ------------------------------------------------------
PCB_L = 26.0          # along X (USB end to battery end)
PCB_W = 17.5          # along Y
PCB_T = 1.2
PAD_INSET = 1.8       # pad centre to the nearest board edges
HOLE_D = 1.0          # plated holes in the module
PAD_D = 2.0           # copper pad diameter on the module

USB_W = 8.94          # USB-C receptacle body
USB_D = 7.35
USB_H = 3.2
USB_OVERHANG = 0.6    # how far the receptacle sticks out past the board edge

STANDOFF = 2.5        # header spacer height: module bottom above the main PCB
PIN_SQ = 0.64         # square header pin through each pad
PIN_BELOW = 3.0
PIN_ABOVE = 1.0

FP_PAD_SIZE = 2.0     # footprint pads on the main PCB
FP_PAD_DRILL = 1.0

# ---- Derived (footprint coordinates) --------------------------------------
x0, x1 = -PAD_INSET, PCB_L - PAD_INSET
y0, y1 = -PAD_INSET, PCB_W - PAD_INSET
cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
x_right = x1 - PAD_INSET
span = PCB_W - 2 * PAD_INSET

# Battery end, top to bottom: OUT+, B+, B-, OUT- (evenly spaced)
PADS = {
    1: ("IN+", 0.0, 0.0),
    2: ("IN-", 0.0, span),
    5: ("OUT+", x_right, 0.0),
    3: ("B+", x_right, span / 3),
    4: ("B-", x_right, 2 * span / 3),
    6: ("OUT-", x_right, span),
}
usb_x0 = x0 - USB_OVERHANG
z_pcb = STANDOFF
z_top = STANDOFF + PCB_T


def build_model():
    m = Model(NAME)
    pcb = m.box(cx, cy, z_pcb, PCB_L, PCB_W, PCB_T)
    for _, x, y in PADS.values():
        pcb -= m.cyl(x, y, z_pcb - 0.5, HOLE_D, PCB_T + 1)
    m.add(pcb, BLUE, "PCB")

    pin_len = PIN_BELOW + z_top + PIN_ABOVE
    for num, (_, x, y) in PADS.items():
        m.ring(x, y, z_top, PAD_D, HOLE_D, f"Pad{num}")
        m.add(m.box(x, y, -PIN_BELOW, PIN_SQ, PIN_SQ, pin_len), GOLD, f"Pin{num}")
        m.add(m.box(x, y, 0, 2.54, 2.54, STANDOFF), BLACK, f"Spacer{num}")

    m.add(m.box(usb_x0 + USB_D / 2, cy, z_top, USB_D, USB_W, USB_H), STEEL, "USB_C")
    m.add(m.box(cx - 1.5, cy, z_top, 4.9, 3.9, 1.5), BLACK, "TP4056")         # ESOP-8
    m.add(m.box(cx + 5.5, cy - 3.0, z_top, 2.9, 1.6, 1.1), BLACK, "DW01A")    # SOT-23-6
    m.add(m.box(cx + 5.5, cy + 3.0, z_top, 3.0, 4.4, 1.0), BLACK, "FS8205A")  # TSSOP-8

    for label, x, col in (("LED_CHG", cx - 6.0, RED), ("LED_FULL", cx - 3.0, GREEN)):
        m.add(m.box(x, y0 + 1.6, z_top, 1.6, 0.8, 0.3), WHITE, f"{label}_body")
        m.add(m.box(x, y0 + 1.6, z_top + 0.3, 1.0, 0.6, 0.25), col, label)

    for x, y, col, label in [
        (cx - 1.5, cy + 3.6, BLACK, "R_PROG"), (cx - 1.5, cy - 3.6, BLACK, "R1"),
        (cx + 1.8, cy + 3.6, TAN, "C1"), (cx + 1.8, cy - 3.6, TAN, "C2"),
        (cx + 8.6, cy - 3.0, BLACK, "R2"), (cx + 8.6, cy + 3.0, TAN, "C3"),
    ]:
        m.passive_0603(x, y, z_top, col, label)
    m.export()


def build_footprint():
    fp = Footprint(
        NAME,
        "USB-C TP4056 Li-ion charger module with DW01A/FS8205A protection, "
        "raised 2.5 mm on a header pin through each pad",
        "TP4056 charger lithium USB-C module")
    fp.text("Reference", "REF**", cx, y0 - 1.5, "F.SilkS")
    fp.text("Value", NAME, cx, y1 + 1.5, "F.Fab")
    fp.text("user", "${REFERENCE}", cx, cy, "F.Fab")

    # Module board, plus the USB-C receptacle that overhangs the -X edge
    fp.outline(x0, y0, x1, y1, courtyard_margin=None)
    usb_y0, usb_y1 = cy - USB_W / 2, cy + USB_W / 2
    fp.rect(usb_x0, usb_y0, usb_x0 + USB_D, usb_y1, "F.Fab", 0.1)
    fp.text("user", "USB-C", usb_x0 + USB_D / 2, cy, "F.Fab", size=0.8)
    fp.line(x0, usb_y0, usb_x0, usb_y0, "F.SilkS", 0.12)
    fp.line(usb_x0, usb_y0, usb_x0, usb_y1, "F.SilkS", 0.12)
    fp.line(usb_x0, usb_y1, x0, usb_y1, "F.SilkS", 0.12)
    # Courtyard: board + USB overhang, 0.25 mm clearance
    m = 0.25
    crt = [(x0 - m, y0 - m), (x1 + m, y0 - m), (x1 + m, y1 + m), (x0 - m, y1 + m),
           (x0 - m, usb_y1 + m), (usb_x0 - m, usb_y1 + m), (usb_x0 - m, usb_y0 - m),
           (x0 - m, usb_y0 - m)]
    for a, b in zip(crt, crt[1:] + crt[:1]):
        fp.line(a[0], a[1], b[0], b[1], "F.CrtYd", 0.05)

    for num in sorted(PADS):
        name, x, y = PADS[num]
        fp.tht_pad(num, x, y, FP_PAD_SIZE, FP_PAD_DRILL, "rect" if num == 1 else "circle")
        dx = 2.2 if x < cx else -2.2
        fp.text("user", name, x + dx, y, "F.Fab", size=0.7)
    fp.write()


if __name__ == "__main__":
    build_model()
    build_footprint()
