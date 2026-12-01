"""Shared helpers for the module generators in this folder.

Each generator builds a build123d model (exported as STEP to ../3dmodels) and
a matching KiCad footprint (written to ../footprints/Sensor_Custom.pretty)
from one set of dimensions, so the two can never disagree.

Conventions shared by all generators:
  * model origin = footprint origin = centre of pad 1
  * model Z=0 is the top surface of the main PCB
  * model +Y is footprint -Y (KiCad flips Y for 3D models), so the helpers
    below take footprint coordinates and flip them for the model
"""

from pathlib import Path

from build123d import Box, Color, Compound, Cylinder, Pos, export_step

LIBS = Path(__file__).resolve().parent.parent
MODEL_DIR = LIBS / "3dmodels"
FP_DIR = LIBS / "footprints" / "Sensor_Custom.pretty"
MODEL_URI = "${KIPRJMOD}/libs/3dmodels/%s.step"

BLUE = Color(0.05, 0.25, 0.65)
BLACK = Color(0.08, 0.08, 0.08)
GOLD = Color(0.83, 0.69, 0.22)
TAN = Color(0.75, 0.62, 0.45)
GREY = Color(0.55, 0.55, 0.58)
STEEL = Color(0.75, 0.75, 0.78)
RED = Color(0.85, 0.1, 0.1)
GREEN = Color(0.1, 0.75, 0.2)
WHITE = Color(0.92, 0.92, 0.88)


# ---- 3D model ---------------------------------------------------------------

class Model:
    """Collects coloured, labelled solids. All positions are footprint mm."""

    def __init__(self, name):
        self.name = name
        self.parts = []

    def add(self, shape, color, label):
        shape.color = color
        shape.label = label
        self.parts.append(shape)
        return shape

    @staticmethod
    def box(x, y, z_bottom, sx, sy, sz):
        """Box sized (sx, sy, sz) with bottom-centre at footprint (x, y)."""
        return Pos(x, -y, z_bottom + sz / 2) * Box(sx, sy, sz)

    @staticmethod
    def cyl(x, y, z_bottom, d, h):
        return Pos(x, -y, z_bottom + h / 2) * Cylinder(d / 2, h)

    def ring(self, x, y, z, d_out, d_in, label):
        t = 0.035
        shape = self.cyl(x, y, z, d_out, t) - self.cyl(x, y, z - 0.01, d_in, t + 0.02)
        return self.add(shape, GOLD, label)

    def passive_0603(self, x, y, z, color, label):
        """0603 resistor/capacitor lying along X."""
        self.add(self.box(x, y, z, 0.6, 0.8, 0.45), color, label)
        for dx in (-0.4, 0.4):
            self.add(self.box(x + dx, y, z, 0.2, 0.8, 0.47), GREY, f"{label}_cap")

    def export(self):
        model = Compound(children=self.parts, label=self.name)
        out = MODEL_DIR / f"{self.name}.step"
        export_step(model, str(out))
        bb = model.bounding_box()
        print(f"wrote {out}")
        print(f"  bbox X {bb.min.X:.2f}..{bb.max.X:.2f}  Y {bb.min.Y:.2f}..{bb.max.Y:.2f}"
              f"  Z {bb.min.Z:.2f}..{bb.max.Z:.2f}")
        return out


# ---- Footprint ----------------------------------------------------------------

def _n(v):
    return f"{v:.4f}".rstrip("0").rstrip(".")


class Footprint:
    """Minimal KiCad 9 footprint writer."""

    def __init__(self, name, descr, tags):
        self.name = name
        self.descr = descr
        self.tags = tags
        self.items = []

    def text(self, kind, text, x, y, layer, size=1.0, hide=False):
        font = f"(font (size {_n(size)} {_n(size)}) (thickness {_n(size * 0.15)}))"
        hidden = " (hide yes)" if hide else ""
        if kind in ("Reference", "Value"):
            self.items.append(
                f'(property "{kind}" "{text}" (at {_n(x)} {_n(y)} 0) (layer "{layer}"){hidden}'
                f" (effects {font}))")
        else:
            self.items.append(
                f'(fp_text user "{text}" (at {_n(x)} {_n(y)} 0) (layer "{layer}")'
                f" (effects {font}))")

    def rect(self, x0, y0, x1, y1, layer, width):
        self.items.append(
            f"(fp_rect (start {_n(x0)} {_n(y0)}) (end {_n(x1)} {_n(y1)})"
            f' (stroke (width {_n(width)}) (type solid)) (fill no) (layer "{layer}"))')

    def line(self, x0, y0, x1, y1, layer, width):
        self.items.append(
            f"(fp_line (start {_n(x0)} {_n(y0)}) (end {_n(x1)} {_n(y1)})"
            f' (stroke (width {_n(width)}) (type solid)) (layer "{layer}"))')

    def circle(self, x, y, r, layer, width):
        self.items.append(
            f"(fp_circle (center {_n(x)} {_n(y)}) (end {_n(x + r)} {_n(y)})"
            f' (stroke (width {_n(width)}) (type solid)) (fill no) (layer "{layer}"))')

    def tht_pad(self, num, x, y, size, drill, shape="circle"):
        self.items.append(
            f'(pad "{num}" thru_hole {shape} (at {_n(x)} {_n(y)}) (size {_n(size)} {_n(size)})'
            f' (drill {_n(drill)}) (layers "*.Cu" "*.Mask"))')

    def npth(self, x, y, d):
        """Non-plated drilled hole (e.g. ventilation)."""
        self.items.append(
            f'(pad "" np_thru_hole circle (at {_n(x)} {_n(y)}) (size {_n(d)} {_n(d)})'
            f' (drill {_n(d)}) (layers "*.Cu" "*.Mask"))')

    def no_pour_area(self, x0, y0, x1, y1):
        """Rule area on both copper layers where copper pours (planes) are
        not allowed; tracks, vias and pads still are."""
        pts = " ".join(f"(xy {_n(x)} {_n(y)})" for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
        self.items.append(
            '(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (name "no copper pour")'
            ' (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)'
            ' (filled_areas_thickness no)'
            ' (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed)'
            ' (footprints allowed))'
            ' (placement (enabled no) (sheetname ""))'
            ' (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))'
            f' (polygon (pts {pts})))')

    def outline(self, x0, y0, x1, y1, courtyard_margin=0.25):
        """Module outline on silk and fab, plus a courtyard around it
        (pass courtyard_margin=None to draw the courtyard yourself)."""
        self.rect(x0, y0, x1, y1, "F.SilkS", 0.12)
        self.rect(x0, y0, x1, y1, "F.Fab", 0.1)
        if courtyard_margin is not None:
            m = courtyard_margin
            self.rect(x0 - m, y0 - m, x1 + m, y1 + m, "F.CrtYd", 0.05)

    def write(self):
        lines = [
            f'(footprint "{self.name}"',
            "\t(version 20241229)",
            '\t(generator "pcbnew")',
            '\t(generator_version "9.0")',
            '\t(layer "F.Cu")',
            f'\t(descr "{self.descr}")',
            f'\t(tags "{self.tags}")',
        ]
        lines += ["\t" + item for item in self.items if item.startswith("(property")]
        lines.append("\t(attr through_hole)")
        lines += ["\t" + item for item in self.items if not item.startswith("(property")]
        lines.append(
            f'\t(model "{MODEL_URI % self.name}"'
            " (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))")
        lines.append(")")
        out = FP_DIR / f"{self.name}.kicad_mod"
        FP_DIR.mkdir(parents=True, exist_ok=True)
        out.write_text("\n".join(lines) + "\n")
        print(f"wrote {out}")
        return out
