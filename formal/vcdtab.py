#!/usr/bin/env python3
"""Print selected signals of a SymbiYosys counterexample VCD as a table.

Usage:
    python formal/vcdtab.py TRACE.vcd [PATTERN ...]

PATTERN is a substring or glob matched against the full hierarchical signal
name (e.g. 'h_bw', '*u_lane.pc'). Without patterns, top-level signals of the
harness are printed. One row per clock cycle (rising edge of `clk`); values
are hex for vectors. Stdlib only.
"""

from __future__ import annotations

import fnmatch
import sys


def parse(path):
    sigs = {}  # id -> (name, width)
    scope = []
    changes = []  # (time, id, value)
    t = 0
    with open(path) as f:
        in_defs = True
        for line in f:
            tok = line.split()
            if not tok:
                continue
            if in_defs:
                if tok[0] == "$scope":
                    scope.append(tok[2])
                elif tok[0] == "$upscope":
                    scope.pop()
                elif tok[0] == "$var":
                    width, ident, name = int(tok[2]), tok[3], tok[4]
                    full = ".".join(scope + [name])
                    sigs.setdefault(ident, []).append((full, width))
                elif tok[0] == "$enddefinitions":
                    in_defs = False
                continue
            c = tok[0]
            if c[0] == "#":
                t = int(c[1:])
            elif c[0] in "01xz" and len(tok) == 1:
                changes.append((t, c[1:], c[0]))
            elif c[0] == "b":
                changes.append((t, tok[1], c[1:]))
    return sigs, changes


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    sigs, changes = parse(sys.argv[1])
    pats = sys.argv[2:]
    names = {}
    for ident, lst in sigs.items():
        for full, width in lst:
            short = full.split(".", 1)[1] if "." in full else full
            if pats:
                ok = any(fnmatch.fnmatch(short, p) or fnmatch.fnmatch(full, p) or p == short.split(".")[-1]
                         for p in pats)
            else:
                ok = "." not in short
            if ok:
                names[short] = (ident, width)
    clk = None
    for ident, lst in sigs.items():
        for full, _ in lst:
            if full.split(".")[-1] == "clk" and full.count(".") == 1:
                clk = ident
    cur = {}
    rows = []
    last_t = None
    times = sorted({t for t, _, _ in changes})
    by_t = {}
    for t, i, v in changes:
        by_t.setdefault(t, []).append((i, v))
    for t in times:
        for i, v in by_t[t]:
            cur[i] = v
        if clk is None or cur.get(clk) == "1":
            if t != last_t:
                rows.append(dict(cur))
                last_t = t
    cols = sorted(names)
    def fmt(v, w):
        if v is None:
            return "-"
        if w == 1:
            return v
        try:
            return format(int(v, 2), "x")
        except ValueError:
            return v
    print("step " + " ".join(cols))
    for n, r in enumerate(rows):
        print(f"{n:4d} " + " ".join(fmt(r.get(names[c][0]), names[c][1]) for c in cols))
    return 0


if __name__ == "__main__":
    sys.exit(main())
