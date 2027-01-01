# SPDX-License-Identifier: Apache-2.0
"""tools/calib/sdf_taps.py on a small synthetic SDF.

Run: .venv/bin/python -m pytest -p no:cacheprovider tools/calib/tests
"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # tools/

from calib.sdf_taps import line_arrivals, parse_sdf, ring_period, summarise  # noqa: E402


def _cell(ctype, inst, arcs):
    body = "".join(f"    (IOPATH {a} {b} ({r}:{r}:{r}) ({f}:{f}:{f}))\n" for a, b, r, f in arcs)
    return (f" (CELL\n  (CELLTYPE \"{ctype}\")\n  (INSTANCE {inst})\n  (DELAY\n   (ABSOLUTE\n"
            f"{body}   )\n  )\n )\n")


def _sdf(ntaps=4):
    tdc = [r"g_tdc\[0\]\.u_tdc\.tdc_b0\.u_cell"] + [
        rf"g_tdc\[0\]\.u_tdc\.g_line\[{i}\]\.tdc_b\.u_cell" for i in range(1, ntaps)]
    ro = [r"u_ro\.ro_nand\.u_cell", r"u_ro\.ro_s0\.u_cell", r"u_ro\.g_stg\[1\]\.ro_s\.u_cell"]
    intc = ["    (INTERCONNECT _1_.Y %s.A (0.010:0.010:0.010) (0.010:0.010:0.010))" % tdc[0]]
    for a, b in zip(tdc, tdc[1:]):
        intc.append(f"    (INTERCONNECT {a}.X {b}.A (0.002:0.002:0.002) (0.001:0.001:0.001))")
    intc.append(f"    (INTERCONNECT {ro[0]}.Y {ro[1]}.A (0.100:0.100:0.100) (0.100:0.100:0.100))")
    intc.append(f"    (INTERCONNECT {ro[2]}.X {ro[0]}.B (0.000:0.000:0.000) (0.000:0.000:0.000))")
    top = (" (CELL\n  (CELLTYPE \"top\")\n  (INSTANCE)\n  (DELAY\n   (ABSOLUTE\n"
           + "\n".join(intc) + "\n   )\n  )\n )\n")
    cells = [_cell("sg13cmos5l_buf_1", t, [("A", "X", "0.070", "0.060")]) for t in tdc]
    cells.append(_cell("sg13cmos5l_nand2_1", ro[0], [("A", "Y", "0.300", "0.400")]))
    cells += [_cell("sg13cmos5l_dlygate4sd3_1", r, [("A", "X", "0.500", "0.600")]) for r in ro[1:]]
    flop = (" (CELL\n  (CELLTYPE \"dff\")\n  (INSTANCE _9_)\n  (DELAY\n   (ABSOLUTE\n"
            "    (IOPATH (posedge CLK) Q (0.3:0.3:0.3) (0.3:0.3:0.3))\n   )\n  )\n )\n")
    return ("(DELAYFILE\n (SDFVERSION \"3.0\")\n (DIVIDER .)\n (TIMESCALE 1ns)\n"
            + top + "".join(cells) + flop + ")\n")


def test_line_arrivals_and_summary():
    cells, intcs, scale = parse_sdf(_sdf())
    assert scale == 1.0
    d = line_arrivals(cells, intcs, "tdc0", ntaps=4)
    assert d["stage_rise"] == pytest.approx([0.080, 0.072, 0.072, 0.072])
    assert d["stage_fall"] == pytest.approx([0.070, 0.061, 0.061, 0.061])
    assert d["arr_rise"][-1] == pytest.approx(0.080 + 3 * 0.072)
    s = summarise(d, period_ns=0.2)
    assert s["tau_rise_ps"] == pytest.approx(72.0)
    assert s["tau_fall_ps"] == pytest.approx(61.0)
    assert s["dnl_rise_max_lsb"] == pytest.approx(0.0, abs=1e-9)
    # arrivals relative to tap 0: 0, 72, 144, 216 ps -> 3 taps within 200 ps
    assert s["taps_per_period_rise"] == 3


def test_ring_period():
    cells, intcs, _ = parse_sdf(_sdf())
    r = ring_period(cells, intcs, nstg=2)
    # nand A->Y + wire into s0 + s0 + g_stg[1] (+0 wires), rise + fall
    assert r["ro_period_ns"] == pytest.approx((0.3 + 0.1 + 0.5 + 0.5) + (0.4 + 0.1 + 0.6 + 0.6))


def test_missing_instance():
    cells, intcs, _ = parse_sdf(_sdf())
    with pytest.raises(KeyError):
        line_arrivals(cells, intcs, "tdc1", ntaps=4)
