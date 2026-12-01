"""Check every schematic part: footprint exists, symbol pins match the pads,
3D model present.

Usage (any python3): python3 audit.py <netlist> [<project dir>]"""
import re, os, sys
KS = "/Applications/KiCad/KiCad.app/Contents/SharedSupport"
PRJ = os.path.abspath(sys.argv[2] if len(sys.argv) > 2 else
                      os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "kicad"))
net = open(sys.argv[1]).read()

def expand(u):
    return (u.replace("${KICAD9_FOOTPRINT_DIR}", f"{KS}/footprints")
             .replace("${KICAD9_3DMODEL_DIR}", f"{KS}/3dmodels").replace("${KIPRJMOD}", PRJ))

libs = {}
for t in (open(f"{KS}/template/fp-lib-table").read(), open(f"{PRJ}/fp-lib-table").read()):
    for n, u in re.findall(r'\(lib \(name "?([^")]+)"?\)\(type "?KiCad"?\)\(uri "?([^")]+)"?\)', t):
        libs[n] = expand(u)

lp = {}
for m in re.finditer(r'\(libpart \(lib "([^"]*)"\) \(part "([^"]*)"\)(.*?)\(pins(.*?)\)\)\)', net, re.S):
    lp[(m.group(1), m.group(2))] = {n: nm for n, nm in re.findall(r'\(pin \(num "([^"]+)"\) \(name "([^"]*)"', m.group(4))}

comps = re.findall(r'\(comp \(ref "([^"]+)"\)\s*\(value "([^"]*)"\)\s*\(footprint "([^"]*)"\).*?\(libsource \(lib "([^"]*)"\) \(part "([^"]*)"\)', net, re.S)
key = lambda c: (re.sub(r'\d', '', c[0]), int(re.sub(r'\D', '', c[0])))
for ref, val, fp, lib, part in sorted(comps, key=key):
    if not fp:
        print(f"{ref:4} {val:20} NO FOOTPRINT"); continue
    nick, name = fp.split(":")
    path = f"{libs.get(nick, '?')}/{name}.kicad_mod"
    if not os.path.exists(path):
        print(f"{ref:4} {val:20} {fp}  FOOTPRINT NOT FOUND"); continue
    t = open(path).read()
    pads = {p for p in re.findall(r'\(pad "([^"]*)"', t) if p}
    sp = lp.get((lib, part), {})
    pin_ok = "pins ok" if set(sp) == pads else f"PIN MISMATCH sym {sorted(sp)} pads {sorted(pads)}"
    ms = re.findall(r'\(model "([^"]+)"', t)
    if ms:
        mp = expand(ms[0]); base = mp.rsplit(".", 1)[0]
        m3d = "3D ok" if any(os.path.exists(base + e) for e in (".step", ".stp", ".wrl")) else "3D MISSING"
    else:
        m3d = "NO 3D MODEL"
    print(f"{ref:4} {val:20} {fp:62} {pin_ok}, {m3d}")
