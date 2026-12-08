#!/usr/bin/env python3
"""netlist_stats.py <name> <netlist.json[.gz]> <wall_seconds> <rc>
Read the Yosys JSON netlist written by scripts/synth.sh and write benchmarks/<name>/results.json.

Atoms (same composition as a VTR atom netlist): 6-LUTs ($lut) + flip-flops ($_DFF*) + adder
bits ($alu Y width) + multipliers ($mul) + RAM slices ($mem_v2: one per data bit per 2048-deep
chunk) + I/O bits.
Logic depth: max LUTs on a combinational path between start points (inputs, FF outputs, memory
outputs) and end points (outputs, FF inputs, memory inputs). Adders/multipliers pass through
with 0 LUTs; single-input buffer LUTs count 0.
Avg fanout: mean number of sinks per driven net bit.
"""
import gzip, json, math, os, sys
from collections import defaultdict, deque

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAM_CHUNK = 2048


def is_ff(t):
    return t.startswith(("$_DFF", "$_SDFF", "$_DLATCH", "$_ALDFF", "$_DFFSR", "$_DFFE"))


def pint(v):
    return int(v, 2) if isinstance(v, str) else int(v)


def stats(path):
    op = gzip.open if path.endswith(".gz") else open
    mods = json.load(op(path, "rt"))["modules"]
    top = next((m for m in mods.values() if pint(m.get("attributes", {}).get("top", "0"))), None)
    if top is None:
        top = next(iter(mods.values()))
    luts = ffs = adders = mults = ram = ios = 0
    other = defaultdict(int)
    starts, ends = set(), set()
    nodes = []                         # (weight, ins, outs)
    sinks = defaultdict(int)
    drivers = set()
    for p in top["ports"].values():
        bits = [b for b in p["bits"] if isinstance(b, int)]
        ios += len(p["bits"])
        if p["direction"] == "input":
            starts.update(bits); drivers.update(bits)
        else:
            ends.update(bits)
            for b in bits: sinks[b] += 1
    for c in top["cells"].values():
        t, pd, cn = c["type"], c.get("port_directions", {}), c["connections"]
        ins = [b for p, bs in cn.items() if pd.get(p) == "input" for b in bs if isinstance(b, int)]
        outs = [b for p, bs in cn.items() if pd.get(p) == "output" for b in bs if isinstance(b, int)]
        if is_ff(t):
            ffs += 1
            ins = [b for b in cn.get("D", []) if isinstance(b, int)] + \
                  [b for p in cn if p not in ("D", "Q") for b in cn[p] if isinstance(b, int)]
            outs = [b for b in cn.get("Q", []) if isinstance(b, int)]
            ends.update(ins); starts.update(outs)
        elif t == "$mem_v2" or t.startswith("$mem"):
            w, s = pint(c["parameters"]["WIDTH"]), pint(c["parameters"]["SIZE"])
            ram += w * math.ceil(s / RAM_CHUNK)
            ends.update(ins); starts.update(outs)
        elif t == "$lut":
            luts += 1
            w = pint(c["parameters"]["WIDTH"]); m = pint(c["parameters"]["LUT"])
            nodes.append((0 if (w == 1 and m == 2) else 1, ins, outs))
        else:
            if t == "$alu": adders += pint(c["parameters"]["Y_WIDTH"])
            elif t == "$mul": mults += 1
            else: other[t] += 1
            nodes.append((0, ins, outs))
        for b in ins: sinks[b] += 1
        drivers.update(outs)

    # longest LUT path (topological over combinational nodes)
    driver = {}
    for i, (_, _, outs) in enumerate(nodes):
        for b in outs: driver[b] = i
    fan = defaultdict(list); indeg = [0] * len(nodes)
    for i, (_, ins, _) in enumerate(nodes):
        for b in set(ins):
            d = driver.get(b)
            if d is not None: fan[d].append(i); indeg[i] += 1
    din = [0] * len(nodes); nd = [0] * len(nodes)
    q = deque(i for i in range(len(nodes)) if indeg[i] == 0); seen = 0
    while q:
        i = q.popleft(); seen += 1
        nd[i] = din[i] + nodes[i][0]
        for j in fan[i]:
            if nd[i] > din[j]: din[j] = nd[i]
            indeg[j] -= 1
            if indeg[j] == 0: q.append(j)
    depth = max((nd[driver[b]] for b in ends if b in driver), default=0)
    nets = [b for b in drivers if sinks.get(b, 0) > 0]
    fo = sum(sinks[b] for b in nets) / len(nets) if nets else 0
    atoms = luts + ffs + adders + mults + ram + ios
    return {"atoms": atoms, "luts": luts, "ffs": ffs, "adders": adders, "mults": mults,
            "ram_slices": ram, "ios": ios, "atoms_no_io": atoms - ios, "nets": len(nets),
            "avg_fanout": round(fo, 1), "logic_depth": depth, "comb_loops": seen != len(nodes),
            "other_cells": dict(other)}


def main():
    name, path, wall, rc = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    r = {"name": name, "flow": "yosys-generic", "status": "ok" if rc == 0 else "fail",
         "flow_seconds": wall}
    if rc == 0 and os.path.exists(path):
        r.update(stats(path))
    out = os.path.join(ROOT, "benchmarks", name, "results.json")
    json.dump(r, open(out, "w"), indent=1)
    print(f"{name}: status={r['status']} atoms={r.get('atoms')} depth={r.get('logic_depth')} "
          f"luts={r.get('luts')} ffs={r.get('ffs')} adders={r.get('adders')} mults={r.get('mults')} "
          f"ram={r.get('ram_slices')} t={wall}s")


if __name__ == "__main__":
    main()
