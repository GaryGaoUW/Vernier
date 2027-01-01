#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Quick static timing estimate on the local Yosys netlist (no placement).

    python scripts/sta.py [--netlist runs/local/synth.v] [--corner slow|typ|fast]
                          [--top 20] [--period 20] [--wire-ff 5]

Model (deliberately simple, for ranking paths before a GDS run):
- Liberty NLDM tables (cell_rise/cell_fall, rise/fall_transition), worst of rise and
  fall, no unateness tracking.
- Net load = sum of sink pin caps + wire_ff * fanout (fF). Post-route long wires
  are NOT modelled, so real slack is worse; use the ranking and logic shape.
- Nets with fanout > --max-fanout are modelled as the buffer tree PnR repair builds:
  the driver sees max-fanout sinks, plus ceil(log_F(fanout)) - 1 buf_4 stages.
- Start points: flop CLK->Q (ideal clock), input ports (input delay 20 % of period,
  as in base.sdc). End points: flop D/setup, output ports (output delay 20 %).
- False paths as in src/vernier.sdc: nothing propagates through the hand-instantiated
  TDC/FDLY/ring-oscillator cells.
"""

from __future__ import annotations

import argparse
import bisect
import collections
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIBS = {
    "slow": "pdk/lib/sg13cmos5l_stdcell_slow_1p08V_125C.lib",
    "typ": "pdk/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib",
    "fast": "pdk/lib/sg13cmos5l_stdcell_fast_1p32V_m40C.lib",
}
FALSE_RX = re.compile(r"(tdc_b|fdly_b|ro_s|ro_nand)")
OUT_PINS = {"X", "Y", "Q", "Q_N", "L_HI", "L_LO"}


# ----------------------------------------------------------------------------
# Liberty
# ----------------------------------------------------------------------------
class Table:
    def __init__(self, i1, i2, v):
        self.i1, self.i2, self.v = i1, i2, v

    def __call__(self, slew, load):
        def seg(ax, x):
            k = min(max(bisect.bisect_left(ax, x) - 1, 0), len(ax) - 2)
            t = (x - ax[k]) / (ax[k + 1] - ax[k])
            return k, t
        a, ta = seg(self.i1, slew)
        b, tb = seg(self.i2, load)
        v = self.v
        top = v[a][b] + tb * (v[a][b + 1] - v[a][b])
        bot = v[a + 1][b] + tb * (v[a + 1][b + 1] - v[a + 1][b])
        return top + ta * (bot - top)   # linear extrapolation outside the table


def _block(s, start):
    """Return the text of the {...} block starting at the first '{' after start."""
    i = s.index("{", start)
    depth = 0
    for j in range(i, len(s)):
        if s[j] == "{":
            depth += 1
        elif s[j] == "}":
            depth -= 1
            if depth == 0:
                return s[i + 1:j], j + 1
    raise ValueError("unbalanced liberty")


def _table(blk, kind):
    m = re.search(kind + r"\s*\([^)]*\)\s*\{", blk)
    if not m:
        return None
    body, _ = _block(blk, m.start())
    i1 = [float(x) for x in re.search(r'index_1\s*\("([^"]*)"', body).group(1).split(",")]
    i2m = re.search(r'index_2\s*\("([^"]*)"', body)
    rows = re.findall(r'"([^"]*)"', body.split("values", 1)[1])
    v = [[float(x) for x in r.split(",")] for r in rows]
    if not i2m:  # 1-D (e.g. constraint tables indexed by one slew)
        return Table(i1, [0.0, 1.0], [[x[0], x[0]] for x in v] if len(v[0]) == 1 else [[x, x] for x in v[0]])
    return Table(i1, [float(x) for x in i2m.group(1).split(",")], v)


def load_liberty(path):
    s = open(path).read()
    cells = {}
    for m in re.finditer(r"\n\s*cell\s*\(\s*\"?(\w+)\"?\s*\)", s):
        name = m.group(1)
        body, _ = _block(s, m.end())
        pins = {}
        arcs = []   # (from_pin, to_pin, delay_tbls, slew_tbls, kind)
        setup = {}
        for pm in re.finditer(r"\n\s*pin\s*\(\s*\"?(\w+)\"?\s*\)", body):
            pname = pm.group(1)
            pbody, _ = _block(body, pm.end())
            cap = re.search(r"\bcapacitance\s*:\s*([\d.eE+-]+)", pbody)
            dirm = re.search(r"direction\s*:\s*(\w+)", pbody)
            pins[pname] = (dirm.group(1) if dirm else "input", float(cap.group(1)) if cap else 0.0)
            for tm in re.finditer(r"\n\s*timing\s*\(\s*\)", pbody):
                tbody, _ = _block(pbody, tm.end())
                rel = re.search(r'related_pin\s*:\s*"?(\w+)"?', tbody)
                ttype = re.search(r"timing_type\s*:\s*(\w+)", tbody)
                ttype = ttype.group(1) if ttype else "combinational"
                if ttype in ("setup_rising",):
                    t = _table(tbody, "rise_constraint") or _table(tbody, "fall_constraint")
                    setup[pname] = t
                    continue
                if ttype not in ("combinational", "rising_edge", "combinational_rise",
                                 "combinational_fall", "preset", "clear"):
                    continue
                if ttype in ("preset", "clear"):
                    continue  # async reset arcs: not timed here
                d = [t for t in (_table(tbody, "cell_rise"), _table(tbody, "cell_fall")) if t]
                sl = [t for t in (_table(tbody, "rise_transition"), _table(tbody, "fall_transition")) if t]
                if rel and d:
                    arcs.append((rel.group(1), pname, d, sl, ttype))
        cells[name] = {"pins": pins, "arcs": arcs, "setup": setup}
    return cells


# ----------------------------------------------------------------------------
# Netlist
# ----------------------------------------------------------------------------
def load_netlist(path):
    s = open(path).read()
    ports_in, ports_out = set(), set()
    for m in re.finditer(r"^\s*(input|output)\s+(?:wire\s+)?(?:\[(\d+):(\d+)\]\s+)?(\\?\S+)\s*;", s, re.M):
        kind, hi, lo, name = m.groups()
        name = name.replace("\\", "")
        bits = [f"{name}[{i}]" for i in range(int(lo), int(hi) + 1)] if hi else [name]
        (ports_in if kind == "input" else ports_out).update(bits)
    insts = []
    for typ, name, body in re.findall(r"^\s+(sg13cmos5l_\w+)\s+(\\?\S+)\s+\((.*?)\);", s, re.M | re.S):
        conns = {p: n.strip().replace("\\", "").replace(" ", "")
                 for p, n in re.findall(r"\.(\w+)\(([^()]*)\)", body)}
        insts.append((typ, name.replace("\\", ""), conns))
    # assigns: net = net
    alias = {}
    for a, b in re.findall(r"^\s*assign\s+(\\?\S+)\s*=\s*(\\?[^;]+?)\s*;", s, re.M):
        alias[a.replace("\\", "").replace(" ", "")] = b.replace("\\", "").replace(" ", "")
    return ports_in, ports_out, insts, alias


# ----------------------------------------------------------------------------
# STA
# ----------------------------------------------------------------------------
def run(args):
    lib = load_liberty(os.path.join(ROOT, LIBS[args.corner]))
    pin_in, pin_out, insts, alias = load_netlist(args.netlist)
    T = args.period
    io_delay = 0.2 * T

    def canon(n):
        seen = 0
        while n in alias and seen < 20:
            n, seen = alias[n], seen + 1
        return n

    driver = {}                       # net -> (inst index, out pin)
    sinks = collections.defaultdict(list)  # net -> [(inst index, in pin)]
    for k, (typ, name, conns) in enumerate(insts):
        c = lib.get(typ)
        if c is None:
            continue
        for p, n in conns.items():
            n = canon(n)
            if c["pins"].get(p, ("input",))[0] == "output":
                driver[n] = (k, p)
            else:
                sinks[n].append((k, p))
    for o in pin_out:
        sinks[canon(o)].append((-1, o))

    F = args.max_fanout
    buf = lib["sg13cmos5l_buf_4"]
    def tree(net):
        """(extra buffer stages, fanout seen by each stage) for a high-fanout net."""
        n = len(sinks.get(net, []))
        if n <= F:
            return 0, n
        st = 0
        while F ** (st + 1) < n:
            st += 1
        return st, F

    def load_of(net):
        st, fo = tree(net)
        if st:
            pin = sum(lib[insts[k][0]]["pins"].get(p, ("input", 0.0))[1]
                      for k, p in sinks[net] if k >= 0) / len(sinks[net])
            return fo * (pin + args.wire_ff * 1e-3)
        c = 0.0
        for k, p in sinks.get(net, []):
            if k >= 0:
                c += lib[insts[k][0]]["pins"].get(p, ("input", 0.0))[1]
            else:
                c += 0.005  # output pad load, approx OUTPUT_CAP_LOAD 5 fF
        return c + args.wire_ff * 1e-3 * len(sinks.get(net, []))

    arr = {}    # net -> (arrival ns, slew ns, prev net, via inst)
    def is_false(k):
        return bool(FALSE_RX.search(insts[k][1]))

    # start points
    for n in pin_in:
        n = canon(n)
        if n != "clk":
            arr[n] = (io_delay, 0.1, None, "input")
    for k, (typ, name, conns) in enumerate(insts):
        c = lib.get(typ)
        if not c or is_false(k):
            continue
        for frm, to, d, sl, kind in c["arcs"]:
            if kind == "rising_edge" and to in conns:
                n = canon(conns[to])
                L = load_of(n)
                dl = max(t(0.1, L) for t in d)
                s_ = max(t(0.1, L) for t in sl) if sl else 0.1
                for _ in range(tree(n)[0]):
                    bl = load_of(n)
                    dl += max(t(s_, bl) for t in buf["arcs"][0][2])
                    s_ = max(t(s_, bl) for t in buf["arcs"][0][3])
                arr[n] = (dl, s_, None, name)
        if not c["arcs"] and not any(v[0] == "input" for v in c["pins"].values()):
            for p, n in conns.items():   # tie cells
                arr[canon(n)] = (0.0, 0.05, None, name)

    # combinational propagation in topological order (Kahn)
    comb = {}
    for k, (typ, name, conns) in enumerate(insts):
        c = lib.get(typ)
        if not c or is_false(k):
            continue
        ca = [a for a in c["arcs"] if a[4] != "rising_edge"]
        if ca and not any(a[4] == "rising_edge" for a in c["arcs"]):
            comb[k] = ca
    indeg = {k: 0 for k in comb}
    fan = collections.defaultdict(list)
    for k, ca in comb.items():
        conns = insts[k][2]
        for frm in {a[0] for a in ca}:
            n = canon(conns.get(frm, ""))
            if n in driver and driver[n][0] in comb:
                indeg[k] += 1
                fan[driver[n][0]].append(k)
    q = collections.deque(k for k, d in indeg.items() if d == 0)
    done = 0
    while q:
        k = q.popleft(); done += 1
        typ, name, conns = insts[k]
        for frm, to, d, sl, kind in comb[k]:
            ni = canon(conns.get(frm, "")); no = canon(conns.get(to, ""))
            if ni not in arr or not no:
                continue
            a_in, s_in, _, _ = arr[ni]
            L = load_of(no)
            dl = max(t(s_in, L) for t in d)
            s_o = max(t(s_in, L) for t in sl) if sl else s_in
            st, fo = tree(no)
            for _ in range(st):   # buffer tree stages (buf_4 driving `fo` loads)
                bl = load_of(no)
                bd = max(t(s_o, bl) for t in buf["arcs"][0][2])
                s_o = max(t(s_o, bl) for t in buf["arcs"][0][3])
                dl += bd
            if no not in arr or a_in + dl > arr[no][0]:
                arr[no] = (a_in + dl, s_o, ni, name)
        for j in fan[k]:
            indeg[j] -= 1
            if indeg[j] == 0:
                q.append(j)
    loops = len(comb) - done

    # end points
    ends = []
    for k, (typ, name, conns) in enumerate(insts):
        c = lib.get(typ)
        if not c or is_false(k):
            continue
        for p, st in c["setup"].items():
            n = canon(conns.get(p, ""))
            if n in arr:
                a, s_, _, _ = arr[n]
                su = st(s_, 0.1) if st else 0.1
                ends.append((T - su - a, n, f"{name}/{p}"))
    for o in pin_out:
        n = canon(o)
        if n in arr:
            ends.append((T - io_delay - arr[n][0], n, o))
    ends.sort()

    def path(n):
        out = []
        while n is not None and len(out) < 400:
            a, s_, prev, via = arr[n]
            out.append((n, a, s_, via))
            n = prev
        return out[::-1]

    print(f"corner {args.corner}, period {T} ns, wire {args.wire_ff} fF/sink, "
          f"{len(insts)} cells, {len(ends)} endpoints, {loops} cells in loops (skipped)")
    viol = [e for e in ends if e[0] < 0]
    print(f"WNS {ends[0][0]:.3f} ns, TNS {sum(e[0] for e in viol):.2f} ns, {len(viol)} violating endpoints\n")
    start_groups = collections.Counter()
    for sl_, n, ep in ends[:max(args.top, 200)]:
        p = path(n)
        start_groups[re.sub(r"\[\d+\]", "[]", p[0][0])] += 1
    print("start-point groups among the worst 200 endpoints:")
    for g, c in start_groups.most_common(8):
        print(f"  {c:4d}  {g}")
    print()
    for i, (sl_, n, ep) in enumerate(ends[:args.top]):
        p = path(n)
        print(f"#{i+1} slack {sl_:.3f}  {p[0][0]} -> {ep}  ({len(p)-1} stages)")
        if i < args.detail:
            for net, a, s_, via in p:
                print(f"     {a:7.3f} ns  slew {s_:5.2f}  {net}  [{via}]")
    return 0 if not viol else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--netlist", default=os.path.join(ROOT, "runs/local/synth.v"))
    ap.add_argument("--corner", default="slow", choices=sorted(LIBS))
    ap.add_argument("--period", type=float, default=20.0)
    ap.add_argument("--wire-ff", type=float, default=5.0)
    ap.add_argument("--max-fanout", type=int, default=10, help="MAX_FANOUT_CONSTRAINT")
    ap.add_argument("--top", type=int, default=20)
    ap.add_argument("--detail", type=int, default=1)
    sys.exit(run(ap.parse_args()))


if __name__ == "__main__":
    main()
