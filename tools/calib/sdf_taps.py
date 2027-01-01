# SPDX-License-Identifier: Apache-2.0
"""Post-PnR delay-line model from the signoff SDF files (one per corner).

For every tap i of a delay line (TDC channel 0/1 line, FDLY line) the arrival
time of an input edge at the tap output is

    D_i = sum_{k <= i} (wire_{k-1 -> k} + cell_k)

with cell_k the buf_1 A->X IOPATH delay and wire the INTERCONNECT delay from
the previous tap output (or the line input driver for tap 0). The lines are
non-inverting, so a rising input edge uses the rise delays of every stage and a
falling edge the fall delays: the two polarities have different tap widths.

The SDF comes from OpenSTA after RCX (LibreLane step OpenROAD.STAPostPNR), so
wire RC and the real input slews are included. Triplets (min:typ:max) are
identical within one corner file; the typ value is used.

Usage:
    python -m tools.calib.sdf_taps <stapostpnr dir> [--json out.json]
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import re
import statistics
import sys
from typing import Dict, List, Optional, Tuple

# instance name (SDF escaping removed) -> tap index, per line
_LINES = {
    "tdc0": (r"g_tdc[0].u_tdc.tdc_b0.u_cell", r"g_tdc[0].u_tdc.g_line[{i}].tdc_b.u_cell"),
    "tdc1": (r"g_tdc[1].u_tdc.tdc_b0.u_cell", r"g_tdc[1].u_tdc.g_line[{i}].tdc_b.u_cell"),
    # FDLY tap 0 is the chain input (no buffer); buffers are taps 1..383
    "fdly": (None, r"u_fdly.g_line[{i}].fdly_b.u_cell"),
}
_FIRST_TAP = {"tdc0": 0, "tdc1": 0, "fdly": 1}

_CELL_RE = re.compile(
    r"\(CELL\s+\(CELLTYPE\s+\"([^\"]+)\"\)\s+\(INSTANCE\s*([^)]*)\)(.*?)\n \)", re.S)
_IOPATH_RE = re.compile(r"\(IOPATH\s+(\S+)\s+(\S+)\s+\(([^)]*)\)\s+\(([^)]*)\)\)")
_INTC_RE = re.compile(r"\(INTERCONNECT\s+(\S+)\s+(\S+)\s+\(([^)]*)\)\s+\(([^)]*)\)\)")


def _unescape(name: str) -> str:
    return name.replace("\\", "")


def _typ(triplet: str) -> float:
    parts = triplet.split(":")
    return float(parts[1] if len(parts) == 3 else parts[0])


def parse_sdf(text: str) -> Tuple[Dict[str, Tuple[str, Dict[Tuple[str, str], Tuple[float, float]]]],
                                  Dict[Tuple[str, str], Tuple[float, float]], float]:
    """Return (cells, interconnects, timescale_ns).

    cells[instance] = (celltype, {(in, out): (rise, fall)})
    interconnects[(from_pin, to_pin)] = (rise, fall); pins are 'inst.PIN' or a port.
    Delays are in nanoseconds.
    """
    m = re.search(r"\(TIMESCALE\s+([\d.]+)\s*(ps|ns)\)", text)
    scale = 1.0
    if m:
        scale = float(m.group(1)) * (1e-3 if m.group(2) == "ps" else 1.0)
    cells: Dict[str, Tuple[str, Dict[Tuple[str, str], Tuple[float, float]]]] = {}
    intcs: Dict[Tuple[str, str], Tuple[float, float]] = {}
    for cm in _CELL_RE.finditer(text):
        ctype, inst, body = cm.group(1), _unescape(cm.group(2).strip()), cm.group(3)
        if inst == "":
            for im in _INTC_RE.finditer(body):
                try:
                    intcs[(_unescape(im.group(1)), _unescape(im.group(2)))] = (
                        _typ(im.group(3)) * scale, _typ(im.group(4)) * scale)
                except ValueError:
                    continue
            continue
        paths = {}
        for pm in _IOPATH_RE.finditer(body):
            try:
                paths[(pm.group(1), pm.group(2))] = (_typ(pm.group(3)) * scale,
                                                     _typ(pm.group(4)) * scale)
            except ValueError:
                continue  # empty triplet or edge-qualified port (flops); not needed here
        cells[inst] = (ctype, paths)
    return cells, intcs, scale


def line_arrivals(cells, intcs, line: str, ntaps: int = 384) -> Dict[str, List[float]]:
    """Per-tap stage delays and cumulative arrival (ns) for one line.

    For FDLY the lists start at tap 1 (tap 0 is the unbuffered input).
    Returns {'stage_rise', 'stage_fall', 'arr_rise', 'arr_fall'}; stage k includes
    the wire into tap k (tap 0: wire from the line driver) and the cell delay.
    """
    first, pattern = _LINES[line]
    names = []
    for i in range(_FIRST_TAP[line], ntaps):
        if i == 0 and first is not None:
            names.append(first)
        else:
            names.append(pattern.format(i=i))
    # wire into each tap: find the interconnect ending at <name>.A
    into = {}
    for (src, dst), d in intcs.items():
        if dst.endswith(".A"):
            into.setdefault(dst[:-2], []).append((src, d))
    st_r: List[float] = []
    st_f: List[float] = []
    for i, n in enumerate(names):
        if n not in cells:
            raise KeyError(f"{line}: instance {n} not in SDF")
        rise, fall = cells[n][1][("A", "X")]
        w = into.get(n, [])
        if i > 0:
            w = [x for x in w if x[0] == names[i - 1] + ".X"] or w
        wr = w[0][1][0] if w else 0.0
        wf = w[0][1][1] if w else 0.0
        st_r.append(wr + rise)
        st_f.append(wf + fall)
    arr_r, arr_f, a_r, a_f = [], [], 0.0, 0.0
    for r, f in zip(st_r, st_f):
        a_r += r
        a_f += f
        arr_r.append(a_r)
        arr_f.append(a_f)
    return {"stage_rise": st_r, "stage_fall": st_f, "arr_rise": arr_r, "arr_fall": arr_f}


def summarise(d: Dict[str, List[float]], period_ns: float) -> Dict[str, float]:
    """Tap statistics excluding tap 0 (its delay includes the source mux wire)."""
    out = {}
    for pol in ("rise", "fall"):
        st = d[f"stage_{pol}"][1:]
        arr = d[f"arr_{pol}"]
        mean = statistics.fmean(st)
        out[f"tau_{pol}_ps"] = mean * 1e3
        out[f"tau_{pol}_min_ps"] = min(st) * 1e3
        out[f"tau_{pol}_max_ps"] = max(st) * 1e3
        out[f"tau_{pol}_std_ps"] = statistics.pstdev(st) * 1e3
        out[f"dnl_{pol}_max_lsb"] = max(abs(s / mean - 1.0) for s in st)
        out[f"line_{pol}_ns"] = arr[-1]
        # number of tap outputs an edge has reached one clock period after tap 0
        t0 = arr[0]
        out[f"taps_per_period_{pol}"] = float(sum(1 for a in arr if a - t0 <= period_ns))
    return out


def ring_period(cells, intcs, nstg: int = 96) -> Dict[str, float]:
    """Ring oscillator period estimate (ns) from the SDF.

    Loop: ro_nand (B -> Y) -> ro_s0 -> g_stg[1..nstg-1].ro_s -> ro_nand.B. STA breaks
    the combinational loop at ro_nand.B, so its B -> Y arc is reported as 0; the
    A -> Y arc (same cell, the enable input) is used instead. Each stage passes one
    rising and one falling edge per period, so period = sum(rise) + sum(fall).
    """
    names = ["u_ro.ro_nand.u_cell", "u_ro.ro_s0.u_cell"] + [
        f"u_ro.g_stg[{i}].ro_s.u_cell" for i in range(1, nstg)]
    into = {}
    for (src, dst), d in intcs.items():
        into[dst] = d
    total_r = total_f = 0.0
    for k, n in enumerate(names):
        paths = cells[n][1]
        arc = paths.get(("A", "Y")) or paths.get(("A", "X"))
        total_r += arc[0]
        total_f += arc[1]
        pin = n + (".B" if k == 0 else ".A")
        w = into.get(pin, (0.0, 0.0))
        total_r += w[0]
        total_f += w[1]
    period = total_r + total_f
    return {"ro_period_ns": period, "ro_freq_mhz": 1e3 / period}


def analyse_dir(stadir: str, period_ns: float = 20.0, per_tap: bool = False) -> Dict[str, Dict[str, Dict[str, float]]]:
    """Analyse every corner directory under an OpenROAD.STAPostPNR step directory."""
    res: Dict[str, Dict[str, Dict[str, float]]] = {}
    for sdf in sorted(glob.glob(os.path.join(stadir, "*", "*.sdf"))):
        corner = os.path.basename(os.path.dirname(sdf))
        with open(sdf) as fh:
            cells, intcs, _ = parse_sdf(fh.read())
        res[corner] = {}
        for line in _LINES:
            d = line_arrivals(cells, intcs, line)
            res[corner][line] = summarise(d, period_ns)
            if per_tap:
                for pol in ("rise", "fall"):
                    res[corner][line][f"stage_{pol}_ps"] = [round(x * 1e3, 1) for x in d[f"stage_{pol}"]]
        res[corner]["ro"] = ring_period(cells, intcs)
    return res


def _table(res) -> str:
    rows = ["| corner | line | tau rise ps (min..max) | tau fall ps (min..max) | max DNL r/f LSB | "
            "line ns r/f | taps/period r/f |",
            "|---|---|---|---|---|---|---|"]
    ro_rows = ["", "| corner | ring oscillator period ns | frequency MHz |", "|---|---|---|"]
    for corner, lines in res.items():
        ro_rows.append(f"| {corner} | {lines['ro']['ro_period_ns']:.1f} | {lines['ro']['ro_freq_mhz']:.2f} |")
        for line, s in lines.items():
            if line == "ro":
                continue
            rows.append(
                f"| {corner} | {line} | {s['tau_rise_ps']:.1f} ({s['tau_rise_min_ps']:.0f}..{s['tau_rise_max_ps']:.0f}) "
                f"| {s['tau_fall_ps']:.1f} ({s['tau_fall_min_ps']:.0f}..{s['tau_fall_max_ps']:.0f}) "
                f"| {s['dnl_rise_max_lsb']:.2f} / {s['dnl_fall_max_lsb']:.2f} "
                f"| {s['line_rise_ns']:.2f} / {s['line_fall_ns']:.2f} "
                f"| {s['taps_per_period_rise']:.0f} / {s['taps_per_period_fall']:.0f} |")
    return "\n".join(rows + ro_rows)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("stadir", help="OpenROAD.STAPostPNR step directory (contains <corner>/*.sdf)")
    ap.add_argument("--period", type=float, default=20.0, help="clock period in ns (default 20)")
    ap.add_argument("--json", help="write the summary as JSON")
    ap.add_argument("--per-tap", action="store_true", help="include per-tap stage delays in the JSON")
    ap.add_argument("--source", default="", help="provenance note stored in the JSON")
    a = ap.parse_args(argv)
    res = analyse_dir(a.stadir, a.period, a.per_tap)
    if not res:
        print(f"no <corner>/*.sdf under {a.stadir}", file=sys.stderr)
        return 1
    print(_table({c: {k: v for k, v in l.items()} for c, l in res.items()}))
    if a.json:
        out = {"_source": a.source, "_period_ns": a.period, "corners": res}
        with open(a.json, "w") as fh:
            json.dump(out, fh, indent=1, sort_keys=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
