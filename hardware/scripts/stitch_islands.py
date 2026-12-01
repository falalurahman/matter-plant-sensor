"""Add a GND via inside every plane island, at a point where the other
layer's main plane is solid, so each island is tied to the main ground.

Usage: <kicad python> stitch_islands.py <board.kicad_pcb>"""
import sys

import pcbnew

PCB = sys.argv[1]           # path to the .kicad_pcb
b = pcbnew.LoadBoard(PCB)
mm, ToMM = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
gnd = b.FindNet("GND")
zones = {z.GetLayer(): z for z in b.Zones() if not z.GetIsRuleArea()}

obs = []
for t in b.GetTracks():
    if t.GetNetname() != "GND":
        for L in (pcbnew.F_Cu, pcbnew.B_Cu):
            if t.IsOnLayer(L): obs.append(t.GetEffectiveShape(L))
for fp in b.GetFootprints():
    for p in fp.Pads():
        for L in (pcbnew.F_Cu, pcbnew.B_Cu):
            if p.IsOnLayer(L) and p.GetNetname() != "GND": obs.append(p.GetEffectiveShape(L))
        if p.GetDrillSize().x > 0: obs.append(p.GetEffectiveHoleShape())
for t in b.GetTracks():
    if t.GetClass() == "PCB_VIA": obs.append(t.GetEffectiveShape(pcbnew.F_Cu))

def main_piece(layer):
    poly = zones[layer].GetFilledPolysList(layer)
    i = max(range(poly.OutlineCount()), key=lambda k: poly.Outline(k).Area())
    return poly, i

added = 0
for layer, other in ((pcbnew.F_Cu, pcbnew.B_Cu), (pcbnew.B_Cu, pcbnew.F_Cu)):
    poly, main = main_piece(layer)
    opoly, omain = main_piece(other)
    for i in range(poly.OutlineCount()):
        if i == main: continue
        bb = poly.Outline(i).BBox()
        found = False
        x = ToMM(bb.GetLeft()) + 0.6
        while x < ToMM(bb.GetRight()) and not found:
            y = ToMM(bb.GetTop()) + 0.6
            while y < ToMM(bb.GetBottom()) and not found:
                pt = V(x, y)
                # via ring (r=0.4) must sit fully inside both pieces' copper
                inside = all(poly.Outline(i).PointInside(V(x + dx, y + dy)) and
                             opoly.Outline(omain).PointInside(V(x + dx, y + dy))
                             for dx, dy in ((0, 0), (0.45, 0), (-0.45, 0), (0, 0.45), (0, -0.45)))
                if inside and not any(o.Collide(pcbnew.SHAPE_CIRCLE(pt, mm(0.4)), mm(0.25)) for o in obs):
                    v = pcbnew.PCB_VIA(b); v.SetPosition(pt); v.SetWidth(mm(0.8)); v.SetDrill(mm(0.4))
                    v.SetNet(gnd); b.Add(v); obs.append(v.GetEffectiveShape(pcbnew.F_Cu))
                    added += 1; found = True
                    print(f"{b.GetLayerName(layer)} island {i}: via at ({x:.2f},{y:.2f})")
                y += 0.25
            x += 0.25
        if not found:
            print(f"{b.GetLayerName(layer)} island {i}: no spot (connected through pads only)")

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.BuildConnectivity()
pcbnew.SaveBoard(PCB, b)
for L, z in zones.items():
    print(z.GetZoneName(), "pieces after:", z.GetFilledPolysList(L).OutlineCount())
