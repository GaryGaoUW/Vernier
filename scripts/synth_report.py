#!/usr/bin/env python3
"""Summarise a scripts/synth.sh run and apply the local synthesis gate.

Reads DIR/stat.json (yosys `stat -json -liberty`), DIR/yosys.log, the
liberty file (to classify cells as flop / latch), and the hand-instantiated
cell lists written before and after synthesis. Writes DIR/report.txt and
prints it. Exit status 0 only if every gate check passes.
"""

import argparse
import json
import os
import re
import sys


def liberty_cell_kinds(lib_path):
    """Return {cell_name: 'ff'|'latch'|'comb'} by scanning the liberty text."""
    kinds = {}
    text = open(lib_path, encoding="utf-8", errors="replace").read()
    for m in re.finditer(r"^\s*cell\s*\(\s*\"?([A-Za-z0-9_]+)\"?\s*\)\s*\{", text, re.M):
        name = m.group(1)
        # find the matching closing brace of this cell group
        depth, i = 0, m.end() - 1
        while i < len(text):
            c = text[i]
            if c == "{":
                depth += 1
            elif c == "}":
                depth -= 1
                if depth == 0:
                    break
            i += 1
        body = text[m.end():i]
        if re.search(r"^\s*ff\s*\(", body, re.M):
            kinds[name] = "ff"
        elif re.search(r"^\s*latch\s*\(", body, re.M):
            kinds[name] = "latch"
        else:
            kinds[name] = "comb"
    return kinds


def read_lines(path):
    if not os.path.exists(path):
        return None
    with open(path, encoding="utf-8") as f:
        return [ln.strip() for ln in f if ln.strip()]


def strip_module(names):
    # select -write prints "module/object"
    return sorted(n.split("/", 1)[1] if "/" in n else n for n in names)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--top", required=True)
    ap.add_argument("--lib", required=True)
    ap.add_argument("--core-area", type=float, required=True)
    ap.add_argument("--yosys-rc", type=int, required=True)
    ap.add_argument("--max-util", type=float, default=50.0)
    args = ap.parse_args()

    out = args.out
    lines = []
    fails = []

    def p(s=""):
        lines.append(s)

    log_path = os.path.join(out, "yosys.log")
    log = open(log_path, encoding="utf-8", errors="replace").read() if os.path.exists(log_path) else ""

    p(f"Vernier local synthesis report  (top: {args.top})")
    p(f"liberty: {os.path.relpath(args.lib)}")
    p("")

    stat_path = os.path.join(out, "stat.json")
    if not os.path.exists(stat_path):
        p(f"FAIL: yosys did not produce stat.json (exit {args.yosys_rc}); see {log_path}")
        errs = [ln for ln in log.splitlines() if "ERROR" in ln]
        for ln in errs[-10:]:
            p("  " + ln)
        fails.append("yosys run")
    else:
        stat = json.load(open(stat_path))
        mods = stat.get("modules", {})
        top_key = next((k for k in mods if k.strip("\\") == args.top), None)
        top = mods[top_key] if top_key else (stat.get("design") or {})
        cells = top.get("num_cells_by_type", {})
        area = float(top.get("area", 0.0))
        kinds = liberty_cell_kinds(args.lib)

        util = 100.0 * area / args.core_area
        p(f"Total cell area : {area:,.1f} um^2")
        p(f"Core area       : {args.core_area:,.0f} um^2")
        p(f"Utilisation     : {util:.2f} %  (limit {args.max_util:.0f} %)")
        if util > args.max_util:
            fails.append(f"area {util:.2f}% > {args.max_util}% of core")
            p("  FAIL: area above limit")
        p("")

        flops = sum(n for c, n in cells.items() if kinds.get(c) == "ff")
        lib_latches = sum(n for c, n in cells.items() if kinds.get(c) == "latch")
        generic = {c: n for c, n in cells.items() if c.startswith("$")}
        generic_latches = sum(n for c, n in generic.items() if "latch" in c.lower())
        unmapped = {c: n for c, n in generic.items() if "latch" not in c.lower()}
        p(f"Flops           : {flops}")
        p(f"Latches         : {lib_latches + generic_latches}"
          f"  (mapped {lib_latches}, generic {generic_latches})")
        if lib_latches + generic_latches:
            fails.append("latches present")
            p("  FAIL: latches present")
        if unmapped:
            p(f"Unmapped generic cells: {unmapped}")
            fails.append("unmapped generic cells")
        p("")

        p("Cell histogram:")
        width = max((len(c) for c in cells), default=10)
        for c, n in sorted(cells.items(), key=lambda kv: (-kv[1], kv[0])):
            tag = kinds.get(c, "?" if not c.startswith("$") else "generic")
            p(f"  {c:<{width}}  {n:>7}  {tag}")
        p("")

    # Hand-instantiated delay cells (tagged before synthesis)
    pre = read_lines(os.path.join(out, "hand_pre.txt"))
    post = read_lines(os.path.join(out, "hand_post.txt"))
    p("Hand-instantiated sg13cmos5l_buf_1 / dlygate4sd* cells:")
    if pre is None or post is None:
        p("  (lists not written; yosys stopped early)")
        fails.append("hand-instantiated cell check not run")
    else:
        pre_n, post_n = strip_module(pre), strip_module(post)
        missing = sorted(set(pre_n) - set(post_n))
        p(f"  before synthesis: {len(pre_n)}")
        p(f"  after synthesis : {len(post_n)}")
        if missing:
            fails.append(f"{len(missing)} hand-instantiated cells removed")
            p(f"  FAIL: removed: {missing[:20]}{' ...' if len(missing) > 20 else ''}")
        else:
            p("  all preserved")
    p("")

    # Top-level CHECK passes (not the ones inside `synth`): elaborated RTL,
    # generic netlist after synth, and the final `check -assert` (mapped).
    tops = list(re.finditer(r"^\d+\. Executing CHECK pass", log, re.M))
    counts = []
    for i, t in enumerate(tops):
        end = tops[i + 1].start() if i + 1 < len(tops) else len(log)
        seg = log[t.start():end]
        m = re.search(r"Found and reported (\d+) problems", seg)
        counts.append((int(m.group(1)) if m else None, seg))
    if len(counts) < 3 or counts[-1][0] is None:
        p(f"check           : NOT RUN to completion (yosys exit {args.yosys_rc})")
        fails.append("check not run")
    labels = ["elaborated RTL", "generic netlist", "mapped netlist (-assert)"]
    for (n, seg), label in zip(counts, labels):
        if n is None:
            continue
        p(f"check {label:<25}: " + ("PASS" if n == 0 else f"FAIL ({n} problems)"))
        if n:
            fails.append(f"check {label}: {n} problems")
            for ln in seg.splitlines():
                if ln.startswith("Warning:") or ln.startswith("    "):
                    p("  " + ln)
    if args.yosys_rc != 0 and "yosys run" not in fails:
        fails.append(f"yosys exit {args.yosys_rc}")

    warn = sorted(set(ln for ln in log.splitlines() if ln.startswith("Warning:")))
    p(f"Yosys warnings  : {len(warn)}")
    for ln in warn[:30]:
        p("  " + ln)
    p("")
    netlist = os.path.join(out, "synth.v")
    p(f"Netlist         : {os.path.relpath(netlist)}" + ("" if os.path.exists(netlist) else " (missing)"))
    p("RESULT          : " + ("PASS" if not fails else "FAIL: " + "; ".join(fails)))

    text = "\n".join(lines) + "\n"
    with open(os.path.join(out, "report.txt"), "w") as f:
        f.write(text)
    sys.stdout.write(text)
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
