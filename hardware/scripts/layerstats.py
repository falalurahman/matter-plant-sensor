"""Track length per copper layer and GND plane pieces.

Usage: <kicad python> layerstats.py <board.kicad_pcb>"""
import sys
import pcbnew, collections
b = pcbnew.LoadBoard(sys.argv[1])
L = collections.Counter()
for t in b.GetTracks():
    if t.GetClass() == "PCB_TRACK": L[b.GetLayerName(t.GetLayer())] += pcbnew.ToMM(t.GetLength())
print("track length by layer:", {k: round(v) for k, v in L.items()})
for z in b.Zones():
    if not z.GetIsRuleArea():
        p = z.GetFilledPolysList(z.GetLayer())
        print(f"{z.GetZoneName()}: {p.OutlineCount()} pieces, main {max(p.Outline(i).Area() for i in range(p.OutlineCount()))/1e12:.0f} mm2")
