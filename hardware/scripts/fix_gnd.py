"""Tie GND pads the planes can't reach: short track + via to the other plane,
at the nearest spot where both fit. Also give the switch and the ESP32 GND
pads solid (non-thermal) connections.

Usage: <kicad python> fix_gnd.py <board.kicad_pcb> [REF:PAD ...]
  e.g. fix_gnd.py board.kicad_pcb U3:2   adds a GND via next to U3 pad 2"""
import math, sys
import pcbnew
PCB = sys.argv[1]           # path to the .kicad_pcb
b = pcbnew.LoadBoard(PCB)
mm, ToMM = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
gnd = b.FindNet("GND")

for p in [q for r in ("SW1", "U1") for q in b.FindFootprintByReference(r).Pads()]:
    if p.GetNetname() == "GND":
        p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)

def obstacles(layer):
    out = []
    for t in b.GetTracks():
        if t.GetNetname() != "GND" and t.IsOnLayer(layer):
            out.append(t.GetEffectiveShape(layer))
    for fp in b.GetFootprints():
        for p in fp.Pads():
            if p.GetNetname() != "GND" and p.IsOnLayer(layer):
                out.append(p.GetEffectiveShape(layer))
            if p.GetDrillSize().x > 0 and p.GetNetname() != "GND":
                out.append(p.GetEffectiveHoleShape())
    return out

for spec in sys.argv[2:]:
    ref, num = spec.split(":")
    pad = [p for p in b.FindFootprintByReference(ref).Pads() if p.GetNumber() == num][0]
    px, py = ToMM(pad.GetPosition().x), ToMM(pad.GetPosition().y)
    done = False
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        obs = obstacles(layer) + obstacles(pcbnew.B_Cu if layer == pcbnew.F_Cu else pcbnew.F_Cu)
        for r in [1.6 + 0.2 * k for k in range(25)]:
            for a in range(0, 360, 15):
                vx, vy = px + r * math.cos(math.radians(a)), py + r * math.sin(math.radians(a))
                via_probe = pcbnew.SHAPE_CIRCLE(V(vx, vy), mm(0.4))
                seg = pcbnew.SHAPE_SEGMENT(V(px, py), V(vx, vy), mm(0.5))
                lay_obs = obstacles(layer)
                if any(o.Collide(via_probe, mm(0.3)) for o in obs):
                    continue
                if any(o.Collide(seg, mm(0.25)) for o in lay_obs):
                    continue
                t = pcbnew.PCB_TRACK(b); t.SetStart(V(px, py)); t.SetEnd(V(vx, vy))
                t.SetWidth(mm(0.5)); t.SetLayer(layer); t.SetNet(gnd); b.Add(t)
                v = pcbnew.PCB_VIA(b); v.SetPosition(V(vx, vy)); v.SetWidth(mm(0.8))
                v.SetDrill(mm(0.4)); v.SetNet(gnd); b.Add(v)
                print(f"{spec}: via at ({vx:.2f},{vy:.2f}) on {b.GetLayerName(layer)}, {r:.1f} mm away")
                done = True
                break
            if done: break
        if done: break
    if not done:
        print(f"{spec}: no spot found")

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.BuildConnectivity()
pcbnew.SaveBoard(PCB, b)
