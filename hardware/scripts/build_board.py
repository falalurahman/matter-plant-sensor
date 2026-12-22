"""Populate matter-plant-sensor.kicad_pcb from the schematic netlist.

Long, narrow layout (top to bottom): BH1750, SHT41, ESP32-H2, support parts,
TP4056. Both USB-C ports face the right edge. The 18650 holder is on the back,
below the ESP32 so the cell is not under the antenna.

Usually run through route_all.sh. Standalone, with KiCad's Python:
    <kicad python> build_board.py <netlist> [<project dir>]
The project dir defaults to ../kicad next to this script. The board file is
rebuilt from scratch: every run discards existing placement and routing.
"""
import os
import re
import sys

import pcbnew

KS = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints"
PRJ = os.path.abspath(sys.argv[2] if len(sys.argv) > 2 else
                      os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "kicad"))
PCB = os.path.join(PRJ, "matter-plant-sensor.kicad_pcb")
LIBS = {"esp32h2_mini": f"{PRJ}/libs/footprints/esp32h2_mini.pretty",
        "Sensor_Custom": f"{PRJ}/libs/footprints/Sensor_Custom.pretty"}

# Board outline (mm)
BX0, BY0, BX1, BY1 = 100.0, 100.0, 128.0, 232.2
CX = (BX0 + BX1) / 2

# ref: (x, y, rotation deg) -- footprint origin position
PLACE = {
    # sensors at the top
    "U2": (119.08, 118.0, 180),   # BH1750: body up, header below it
    "U3": (110.19, 132.9, 0),     # SHT41: header at the bottom, body up
    # ESP32-H2 across the board, USB-C at the right edge, antenna at the left
    "U1": (114.06, 146.15, 90),
    # support parts, above the battery (which is on the back)
    "U5": (104.0, 161.0, 0),      # soil probe JST XH
    "SW1": (118.8, 162.0, 0),
    "Q3": (102.5, 170.5, 0), "R8": (111.0, 170.5, 0), "TP6": (125.5, 171.5, 0),
    "Q4": (102.5, 177.5, 0), "R9": (111.0, 177.5, 0), "TP5": (120.5, 177.5, 0),
    "U6": (102.5, 184.5, 0), "TP1": (110.5, 184.0, 0), "TP4": (110.5, 187.5, 0),
    "R7": (115.0, 183.5, 0), "C7": (115.0, 188.8, 0),
    "Q1": (102.5, 195.0, 0),
    "R1": (110.0, 193.0, 0), "R2": (110.0, 196.2, 0), "R3": (110.0, 199.4, 0),
    "TP2": (122.5, 196.2, 0),
    "Q2": (102.5, 205.4, 0),
    "R4": (110.0, 203.4, 0), "R5": (110.0, 206.6, 0), "R6": (110.0, 209.8, 0),
    "TP3": (122.5, 206.6, 0),
    # TP4056 at the bottom, USB-C at the right edge
    "U4": (125.6, 229.5, 180),
    # 18650 holder on the back, below the ESP32 (rotation chosen below so
    # its + contact is at the bottom, next to the TP4056's B+ pad)
    "BT1": (117.0, 185.8, 90),   # x shifted right: clear of the antenna keep-out
}
BACK = {"BT1"}
# reference labels moved to clear spots (absolute mm)
REF_TEXT = {"U2": (114.0, 110.0), "U3": (114.0, 127.0), "U1": (114.0, 146.0),
            "U4": (114.4, 222.6),
            **{r: (118.0, y) for r, y in (("R1", 193.0), ("R2", 196.2), ("R3", 199.4),
                                         ("R4", 203.4), ("R5", 206.6), ("R6", 209.8))}}
MOUNTING_HOLES = [(103.4, 103.4), (124.6, 103.4), (103.4, 128.0), (124.6, 128.0)]
KO = (100.0, 135.5, 105.5, 157.0)   # ESP32 antenna keep-out x0, y0, x1, y1
# Thermal slot between the SHT41 and the ESP32: milled, 1.0 mm wide (JLCPCB
# minimum), rounded ends; leaves bridges at both board edges.
SLOT_ENABLED = False   # thermal slot: routing doesn't fit yet, see notes
SLOT_X0, SLOT_X1, SLOT_Y, SLOT_W = 106.0, 117.5, 135.0, 1.0

# BH1750 stands vertically on a right-angle header at the top edge (sensor
# facing outwards), which frees ~14 mm: move everything below it up.
DY = -14.0
PLACE = {r: (x, y + DY, a) for r, (x, y, a) in PLACE.items()}
PLACE["U2"] = (119.08, 104.2, 0)      # pad 1 (pins run to -X); header 4.2 mm from the top edge
REF_TEXT = {r: (x, y + DY) for r, (x, y) in REF_TEXT.items() if r != "U2"}
REF_TEXT["U2"] = (105.6, 106.4)
MOUNTING_HOLES = MOUNTING_HOLES[:2] + [(x, y + DY) for x, y in MOUNTING_HOLES[2:]]
KO = (KO[0], KO[1] + DY, KO[2], KO[3] + DY)
SLOT_Y += DY
BY1 += DY


def sexpr_blocks(text, head):
    """Yield balanced s-expressions in text starting with '(' + head."""
    i = 0
    while True:
        i = text.find("(" + head, i)
        if i < 0:
            return
        depth = 0
        for k in range(i, len(text)):
            if text[k] == "(":
                depth += 1
            elif text[k] == ")":
                depth -= 1
                if depth == 0:
                    yield text[i:k + 1]
                    i = k + 1
                    break


net_text = open(sys.argv[1]).read()
comps = {}
for blk in sexpr_blocks(net_text, "comp (ref"):
    ref = re.search(r'\(ref "([^"]+)"\)', blk).group(1)
    comps[ref] = {
        "value": re.search(r'\(value "([^"]*)"\)', blk).group(1),
        "footprint": re.search(r'\(footprint "([^"]*)"\)', blk).group(1),
        "uuid": re.findall(r'\(tstamps "([^"]+)"\)', blk)[-1],
    }
pad_nets = {}
for blk in sexpr_blocks(net_text, "net (code"):
    name = re.search(r'\(name "([^"]*)"\)', blk).group(1)
    for ref, pin in re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', blk):
        pad_nets[(ref, pin)] = name

missing = set(comps) - set(PLACE)
assert not missing, f"no placement for {missing}"

# Start from an empty board every run (removing footprints from a loaded
# board breaks pcbnew's footprint loader in standalone Python).
with open(PCB, "w") as f:
    f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n)\n')
board = pcbnew.LoadBoard(PCB)

# JLCPCB board setup (sethhillbrand/kicad_templates, JLCPCB_1-2Layer):
# solder mask and plot settings live in the board file.
dset = board.GetDesignSettings()
dset.m_SolderMaskExpansion = pcbnew.FromMM(0)
dset.m_SolderMaskMinWidth = pcbnew.FromMM(0.12)
po = board.GetPlotOptions()
po.SetFormat(pcbnew.PLOT_FORMAT_GERBER)
po.SetOutputDirectory("gerbers/")
po.SetUseGerberProtelExtensions(False)
po.SetUseGerberAttributes(False)
po.SetCreateGerberJobFile(False)
po.SetSubtractMaskFromSilk(True)
po.SetPlotReference(True)
po.SetPlotValue(False)
po.SetPlotFrameRef(False)
po.SetMirror(False)
po.SetDrillMarksType(pcbnew.DRILL_MARKS_NO_DRILL_SHAPE)
board.SetPlotOptions(po)

nets = {}
for name in sorted(set(pad_nets.values())):
    ni = pcbnew.NETINFO_ITEM(board, name)
    board.Add(ni)
    nets[name] = ni

mm = pcbnew.FromMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))


def place(fp, x, y, rot, back=False):
    fp.SetPosition(V(x, y))
    if back:
        fp.Flip(V(x, y), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    fp.SetOrientationDegrees(rot)


for ref, c in comps.items():
    nick, name = c["footprint"].split(":")
    fp = pcbnew.FootprintLoad(LIBS.get(nick, f"{KS}/{nick}.pretty"), name)
    fp.SetFPID(pcbnew.LIB_ID(nick, name))
    fp.SetReference(ref)
    fp.SetValue(c["value"])
    fp.SetPath(pcbnew.KIID_PATH("/" + c["uuid"]))
    if hasattr(fp, "SetSheetfile"):
        fp.SetSheetfile("matter-plant-sensor.kicad_sch")
        fp.SetSheetname("/")
    if ref.startswith("TP"):
        fp.SetExcludedFromBOM(False)   # the schematic test points are in the BOM
    board.Add(fp)
    x, y, rot = PLACE[ref]
    place(fp, x, y, rot, ref in BACK)
    if ref == "BT1":
        # + contact (pad 1) must be at the bottom, near the TP4056
        p1 = [p for p in fp.Pads() if p.GetNumber() == "1"][0]
        if pcbnew.ToMM(p1.GetPosition().y) < y:
            fp.SetOrientationDegrees(rot + 180)
    if ref in REF_TEXT:
        fp.Reference().SetPosition(V(*REF_TEXT[ref]))
    for pad in fp.Pads():
        n = pad_nets.get((ref, pad.GetNumber()))
        if n:
            pad.SetNet(nets[n])

for k, (x, y) in enumerate(MOUNTING_HOLES):
    fp = pcbnew.FootprintLoad(f"{KS}/MountingHole.pretty", "MountingHole_2.7mm_M2.5")
    fp.SetFPID(pcbnew.LIB_ID("MountingHole", "MountingHole_2.7mm_M2.5"))
    fp.SetReference(f"H{k + 1}")
    fp.SetValue("MountingHole")
    fp.SetBoardOnly(True)
    fp.SetExcludedFromBOM(True)
    board.Add(fp)
    fp.SetPosition(V(x, y))
    fp.Reference().SetVisible(False)

# Board outline
rect = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECT)
rect.SetStart(V(BX0, BY0))
rect.SetEnd(V(BX1, BY1))
rect.SetLayer(pcbnew.Edge_Cuts)
rect.SetWidth(mm(0.1))
board.Add(rect)


# Thermal slot: two straight edges + two semicircular ends on Edge.Cuts
r = SLOT_W / 2
for (xa, ya), (xb, yb) in (() if not SLOT_ENABLED else (((SLOT_X0, SLOT_Y - r), (SLOT_X1, SLOT_Y - r)),
                           ((SLOT_X0, SLOT_Y + r), (SLOT_X1, SLOT_Y + r)))):
    seg = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
    seg.SetStart(V(xa, ya)); seg.SetEnd(V(xb, yb))
    seg.SetLayer(pcbnew.Edge_Cuts); seg.SetWidth(mm(0.05)); board.Add(seg)
for xc, sign in (((SLOT_X0, -1), (SLOT_X1, 1)) if SLOT_ENABLED else ()):
    arc = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_ARC)
    arc.SetArcGeometry(V(xc, SLOT_Y - r), V(xc + sign * r, SLOT_Y), V(xc, SLOT_Y + r))
    arc.SetLayer(pcbnew.Edge_Cuts); arc.SetWidth(mm(0.05)); board.Add(arc)


def keepout(name, x0, y0, x1, y1, pour):
    ko = pcbnew.ZONE(board)
    ko.SetIsRuleArea(True)
    ko.SetZoneName(name)
    ko.SetDoNotAllowTracks(True)
    ko.SetDoNotAllowVias(True)
    ko.SetDoNotAllowCopperPour(pour)
    ko.SetDoNotAllowPads(False)
    ko.SetDoNotAllowFootprints(False)
    ls = pcbnew.LSET()
    ls.AddLayer(pcbnew.F_Cu)
    ls.AddLayer(pcbnew.B_Cu)
    ko.SetLayerSet(ls)
    poly = ko.Outline()
    poly.NewOutline()
    for x, y in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
        poly.Append(mm(x), mm(y))
    board.Add(ko)


# Antenna keep-out: the ESP32-H2 SuperMini's chip antenna sits at the end
# opposite its USB-C port (left end of U1 here). No tracks, vias or copper
# pour under it or just beside it, on either layer.
keepout("ESP32 antenna keep-out", *KO, pour=True)
# The autorouter doesn't know KiCad's 0.5 mm copper-to-edge rule, so keep
# tracks and vias out of a strip along every edge (pads and pours unaffected).
E = 0.95
for k, r in enumerate([(BX0, BY0, BX1, BY0 + E), (BX0, BY1 - E, BX1, BY1),
                       (BX0, BY0, BX0 + E, BY1), (BX1 - E, BY0, BX1, BY1)]):
    keepout(f"Edge keep-out {k + 1}", *r, pour=False)
# keep autorouted tracks/vias off the slot edge (the router adds its 0.25 mm
# clearance on top, giving >= 0.55 mm to the cut)
m = 0.3
if SLOT_ENABLED:
    keepout("Thermal slot keep-out", SLOT_X0 - SLOT_W / 2 - m, SLOT_Y - SLOT_W / 2 - m,
            SLOT_X1 + SLOT_W / 2 + m, SLOT_Y + SLOT_W / 2 + m, pour=False)

# Battery tracks: laid by hand and locked, because the autorouter necks them
# down to 0.15 mm. They carry the whole charge and load current, unfused up to
# the TP4056's protection, so they are 2 mm wide on the back. The - track has
# to cross the ESP32's lower pin row, where it splits into four parallel
# 0.5 mm necks (2 mm of copper in total), 4 mm long.
BAT_W, NECK_W = 2.0, 0.5


def fixed_track(net, width, *pts):
    for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(V(xa, ya)); t.SetEnd(V(xb, yb))
        t.SetWidth(mm(width)); t.SetLayer(pcbnew.B_Cu)
        t.SetNet(nets[net]); t.SetLocked(True)
        board.Add(t)


def pad_xy(ref, num):
    p = [q for q in board.FindFootprintByReference(ref).Pads() if q.GetNumber() == num][0].GetPosition()
    return pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)


BNEG, BPOS = pad_nets[("BT1", "2")], pad_nets[("BT1", "1")]
ex = {n: pad_xy("U1", str(n))[0] for n in range(3, 8)}       # ESP32 lower row, pins 3-7
row = [q for q in board.FindFootprintByReference("U1").Pads() if q.GetNumber() == "5"][0].GetBoundingBox()
ey = pcbnew.ToMM(row.GetCenter().y)                          # copper centre (the hole is off-centre)
necks = [(ex[n] + ex[n + 1]) / 2 for n in range(3, 7)]
ya, yb = ey - 2.9, ey + 2.9                                  # collector bars above/below the row
bx, by = pad_xy("BT1", "2")
fixed_track(BNEG, BAT_W, (bx, by), (bx, ya))
fixed_track(BNEG, BAT_W, (necks[0], ya), (necks[-1], ya))
for x in necks:
    fixed_track(BNEG, NECK_W, (x, ya), (x, yb))
fixed_track(BNEG, BAT_W, (necks[0], yb), (necks[-1], yb))
cxb = 112.95                                                 # clear column between the resistor pads
bm = pad_xy("U4", "4")
fixed_track(BNEG, BAT_W, (cxb, yb), (cxb, bm[1]), bm)
bp, ub = pad_xy("BT1", "1"), pad_xy("U4", "3")
fixed_track(BPOS, BAT_W, bp, (bp[0], ub[1]), ub)

board.BuildConnectivity()
pcbnew.SaveBoard(PCB, board)
bt = board.FindFootprintByReference("BT1")
pads = {p.GetNumber(): (round(pcbnew.ToMM(p.GetPosition().x), 2), round(pcbnew.ToMM(p.GetPosition().y), 2))
        for p in bt.Pads() if p.GetNumber()}
print(f"placed {len(comps)} parts + {len(MOUNTING_HOLES)} holes, {len(nets)} nets; "
      f"BT1 on {'back' if bt.IsFlipped() else 'front'}, pads {pads}")
