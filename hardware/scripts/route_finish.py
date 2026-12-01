"""Import the Freerouting session, pour GND planes on both layers and stitch
them together with vias. GND itself is not routed: every GND pad connects to
the planes.

Usage: <kicad python> route_finish.py <board.kicad_pcb> <board.ses>"""
import sys

import pcbnew

PCB = sys.argv[1]           # path to the .kicad_pcb
STITCH_PITCH = 5.0       # mm grid for stitching vias
VIA_D, VIA_DRILL = 0.8, 0.4
CLEAR = 0.45             # copper clearance around a stitching via (> 0.25 rule)

b = pcbnew.LoadBoard(PCB)
assert pcbnew.ImportSpecctraSES(b, sys.argv[2]), "SES import failed"
mm, ToMM = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
gnd = b.FindNet("GND")
bb = b.GetBoardEdgesBoundingBox()
X0, Y0, X1, Y1 = ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())

# --- GND planes, both layers --------------------------------------------------
for layer, name in ((pcbnew.F_Cu, "GND top"), (pcbnew.B_Cu, "GND bottom")):
    z = pcbnew.ZONE(b)
    z.SetLayer(layer)
    z.SetNet(gnd)
    z.SetZoneName(name)
    z.SetLocalClearance(mm(0.3))
    z.SetMinThickness(mm(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(mm(0.4))
    z.SetThermalReliefSpokeWidth(mm(0.5))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    o = z.Outline()
    o.NewOutline()
    for x, y in [(X0 + 0.3, Y0 + 0.3), (X1 - 0.3, Y0 + 0.3), (X1 - 0.3, Y1 - 0.3), (X0 + 0.3, Y1 - 0.3)]:
        o.Append(mm(x), mm(y))
    b.Add(z)

# --- stitching vias -------------------------------------------------------------
# Obstacles: any copper that isn't GND, every hole, keep-out areas, and the
# footprints of modules soldered flat onto the board (TP4056) where a via
# could touch the module's underside.
obstacles = []   # (shape, extra clearance)
for t in b.GetTracks():
    if t.GetNetname() != "GND":
        for L in (pcbnew.F_Cu, pcbnew.B_Cu):
            if t.IsOnLayer(L):
                obstacles.append(t.GetEffectiveShape(L))
for fp in b.GetFootprints():
    for p in fp.Pads():
        for L in (pcbnew.F_Cu, pcbnew.B_Cu):
            if p.IsOnLayer(L) and p.GetNetname() != "GND":
                obstacles.append(p.GetEffectiveShape(L))
        if p.GetDrillSize().x > 0:
            obstacles.append(p.GetEffectiveHoleShape())

no_go = []       # rectangles (x0, y0, x1, y1) in mm
for z in b.Zones():
    if z.GetIsRuleArea():
        r = z.GetBoundingBox()
        no_go.append((ToMM(r.GetLeft()), ToMM(r.GetTop()), ToMM(r.GetRight()), ToMM(r.GetBottom())))
for fp in b.GetFootprints():            # footprint rule areas (SHT41 no-pour area)
    for z in fp.Zones():
        if z.GetIsRuleArea():
            r = z.GetBoundingBox()
            no_go.append((ToMM(r.GetLeft()), ToMM(r.GetTop()), ToMM(r.GetRight()), ToMM(r.GetBottom())))
for ref in ():                         # no flat-mounted modules left
    r = b.FindFootprintByReference(ref).GetCourtyard(pcbnew.F_CrtYd).BBox()
    no_go.append((ToMM(r.GetLeft()), ToMM(r.GetTop()), ToMM(r.GetRight()), ToMM(r.GetBottom())))


def free(x, y):
    m = VIA_D / 2 + 0.3
    if any(a - m <= x <= c + m and b_ - m <= y <= d + m for a, b_, c, d in no_go):
        return False
    probe = pcbnew.SHAPE_CIRCLE(V(x, y), mm(VIA_D / 2))
    return not any(s.Collide(probe, mm(CLEAR)) for s in obstacles)


added = 0
y = Y0 + 2.5
while y < Y1 - 2.0:
    x = X0 + 2.0
    while x < X1 - 1.9:
        if free(x, y):
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(V(x, y))
            v.SetWidth(mm(VIA_D))
            v.SetDrill(mm(VIA_DRILL))
            v.SetNet(gnd)
            b.Add(v)
            added += 1
        x += STITCH_PITCH
    y += STITCH_PITCH

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.BuildConnectivity()
pcbnew.SaveBoard(PCB, b)
tracks = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"]
print(f"tracks: {len(tracks)} (GND tracks: {sum(t.GetNetname() == 'GND' for t in tracks)}), "
      f"routing vias: {sum(1 for t in b.GetTracks() if t.GetClass() == 'PCB_VIA') - added}, "
      f"stitching vias: {added}")
