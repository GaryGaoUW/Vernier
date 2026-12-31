# SPDX-License-Identifier: Apache-2.0
"""FDLY fine-delay output tests (docs/spec.md v1.2 sections 3.1, 5.4, 5.6, 7).

Run from test/:  make COCOTB_TEST_MODULES=test_fdly  [COCOTB_PLUSARGS=+vn_dnl]

Expected delays come from the behavioural FDLY cells (per-instance real `d`,
rounded to 1 ps): TAP t -> sum of buffers 1..t (tap 0 = chain input).
Lane 0 drives P5 and P6 together (SET pins 5..6), so uo_out[5] is the
undelayed reference edge for uo_out[6].
"""

from __future__ import annotations

import random
from typing import List

import cocotb
from cocotb.triggers import ClockCycles

from test_tdc import (DNL, NTAPS, T, LineModel, bench, fstr, fw, now_ps,  # noqa: F401
                      words)
from vasm import assemble
from vernier import regs as R

I_SET3, I_SET0 = words("set pins, 3\nset pins, 0\n")
FDLY_EN = 1 << 15


def fdly_delays(dut) -> List[int]:
    h = dut.user_project.u_fdly
    return [0] + [int(round(float(h.g_line[i].fdly_b.d.value) * 1000)) for i in range(1, NTAPS)]


def fdly_delay(dd: List[int], tap: int) -> int:
    return sum(dd[1:min(tap, NTAPS - 1) + 1])


class OutMon:
    """Times of uo_out[5] / uo_out[6] changes."""

    def __init__(self, dut):
        self.dut = dut
        self.ev = {5: [], 6: []}
        self.prev = {5: 0, 6: 0}
        self._t = cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await self.dut.uo_out.value_change
            v = self.dut.uo_out.value
            for bit in (5, 6):
                s = str(v[bit])
                if s in "01" and int(s) != self.prev[bit]:
                    self.prev[bit] = int(s)
                    self.ev[bit].append((now_ps(), int(s)))

    def stop(self):
        self._t.cancel()


async def lane0_p5p6(b):
    """Lane 0 SET pins = P5..P6 (owner of all pins is lane 0 after reset)."""
    await b.d.write_reg(R.LANE0_PINCTRL0, (5 << 9) | (2 << 13))


async def pulse_and_measure(b, mon):
    """Lane 0 raises then lowers P5+P6; returns (rise delay, fall delay) of P6 vs P5."""
    n5, n6 = len(mon.ev[5]), len(mon.ev[6])
    await b.force(0, I_SET3)
    await b.force(0, I_SET0)
    await ClockCycles(b.dut.clk, 4)
    e5, e6 = mon.ev[5][n5:], mon.ev[6][n6:]
    assert [v for _, v in e5] == [1, 0], f"P5 edges {e5}"
    assert [v for _, v in e6] == [1, 0], f"P6 edges {e6}"
    return e6[0][0] - e5[0][0], e6[1][0] - e5[1][0]


@cocotb.test()
async def test_fdly_delay_per_tap(dut):
    """FDLY.EN=0: bypass (0 ps). EN=1, TAP t: delay = taps 1..t; TAP > 383 = 383."""
    b = await bench(dut)
    dd = fdly_delays(dut)
    await lane0_p5p6(b)
    mon = OutMon(dut)
    rows = []
    for en, tap in ((0, 0), (0, 200), (1, 0), (1, 1), (1, 2), (1, 10), (1, 100), (1, 243),
                    (1, 300), (1, 383), (1, 384), (1, 400), (1, 511)):
        await b.d.write_reg(R.FDLY, (en << 15) | tap)
        assert await b.d.read1(R.FDLY) == (en << 15) | tap, "FDLY register readback"
        r, f = await pulse_and_measure(b, mon)
        exp = fdly_delay(dd, tap) if en else 0
        rows.append((en, tap, r, f, exp))
        assert abs(r - exp) <= 1 and abs(f - exp) <= 1, \
            f"EN={en} TAP={tap}: delay rise {r} fall {f} ps, expected {exp} ps"
    mon.stop()
    dut._log.info("FDLY (en, tap, rise ps, fall ps, model ps): " + ", ".join(map(str, rows)))
    if not DNL:
        assert rows[-4][2] == 383 * 82


@cocotb.test()
async def test_fdly_lane_writes(dut):
    """MOV FDLY / OUT FDLY from a lane set TAP (EN unchanged); v[8:0] > 383 acts
    as 383; two lanes in the same cycle: lowest-numbered lane wins."""
    b = await bench(dut)
    dd = fdly_delays(dut)
    await lane0_p5p6(b)
    mon = OutMon(dut)
    await b.d.write_reg(R.FDLY, FDLY_EN | 5)
    for w in words("set x, 21\nmov fdly, x\n"):
        await b.force(0, w)
    assert await b.d.read1(R.FDLY) == FDLY_EN | 21, "MOV FDLY, x"
    r, f = await pulse_and_measure(b, mon)
    assert abs(r - fdly_delay(dd, 21)) <= 1
    await b.d.write_reg(R.LANE0_SHIFTCTRL, 1 << 3)          # OUT_SHR
    for w in words("set y, 13\nmov osr, y\nout fdly, 9\n"):
        await b.force(0, w)
    assert await b.d.read1(R.FDLY) == FDLY_EN | 13, "OUT FDLY, 9"
    r, f = await pulse_and_measure(b, mon)
    assert abs(r - fdly_delay(dd, 13)) <= 1
    for w in words("mov fdly, !null\n"):
        await b.force(0, w)
    assert await b.d.read1(R.FDLY) == FDLY_EN | 511, "MOV FDLY, !null -> TAP 511"
    r, f = await pulse_and_measure(b, mon)
    assert abs(r - fdly_delay(dd, 383)) <= 1, "TAP 511 must behave as 383"
    mon.stop()

    # lanes 0 and 1 run `mov fdly, x` in the same cycle (restarted together)
    prog = words("mov fdly, x\nloop: jmp loop\n")
    await b.d.write_imem(0, prog)
    for x0, x1 in ((10, 20), (20, 10)):
        await b.d.write_reg(R.CTRL, 0)
        await b.d.write_reg(R.FDLY, FDLY_EN | 99)
        await b.force(0, words(f"set x, {x0}\n")[0])
        await b.force(1, words(f"set x, {x1}\n")[0])
        await b.d.write_reg(R.CTRL, 0x3 | (0x3 << 4))         # EN + RESTART lanes 0, 1
        await ClockCycles(dut.clk, 4)
        tap = (await b.d.read1(R.FDLY)) & 0x1FF
        assert tap == x0, f"two lanes write FDLY in one cycle: TAP {tap}, lane 0 wrote {x0}"
    # SPEC-ONLY, NOT TESTED HERE: host write vs lane write in the same cycle.


TOGGLE = """
.program toggle6
.wrap_target
    set pins, 1 [15]
    set pins, 0 [15]
.wrap
.lane 0 set_base=6 set_count=1 owns=6
"""


@cocotb.test()
async def test_fdly_tdc_loopback(dut):
    """Self-calibration demo: uo_out[6] is copied (zero delay, testbench) onto
    uio_in[4] = TDC ch0 SRC 12. Each measured edge matches the TDC model for the
    observed output edge time, and the measured delay tracks TAP."""
    b = await bench(dut)
    ln: LineModel = b.lines[0]
    dd = fdly_delays(dut)
    b.drv.uio_set(4, 0)
    out_t = []

    async def loop():
        prev = 0
        while True:
            await dut.uo_out.value_change
            s = str(dut.uo_out.value[6])
            if s in "01" and int(s) != prev:
                prev = int(s)
                b.drv.uio_set(4, prev)
                out_t.append((now_ps(), prev))

    lp = cocotb.start_soon(loop())
    await b.tdc(0, 12, glitch=0, window=383)
    img = assemble(TOGGLE)
    await b.d.load({"imem": img.imem, "regs": img.regs, "enable_mask": 0})
    await b.d.write_reg(R.CTRL, 1 << 4)                      # restart lane 0
    rows = []
    errs = []
    for tap in list(range(0, 384, 32)) + [383]:
        await b.d.write_reg(R.FDLY, FDLY_EN | tap)
        await b.d.write_reg(R.CTRL, 1)                       # run lane 0
        await ClockCycles(dut.clk, 70)                       # ~4 edges
        await b.d.write_reg(R.CTRL, 0)                       # stop (pins held)
        c, f = await b.last(0)
        t_out, v = out_t[-1]
        E, k = ln.detect(t_out)
        exp = (b.tb_at(E), fw(k, v))
        if (c, f) != exp:
            errs.append(f"TAP {tap}: LAST {c} {fstr(f)} expected {exp[0]} {fstr(exp[1])}")
        # launch clock edge = last clock edge at or before t_out - delay
        delay_model = fdly_delay(dd, tap)
        launch = (t_out - delay_model) // T * T
        # measured: E - fine*tau(LUT centre) - launch
        kk = f & 511
        meas = (E - launch) - (ln.D[kk - 1] + ln.D[kk]) / 2
        rows.append((tap, kk, round(meas), delay_model))
    lp.cancel()
    dut._log.info("loopback (TAP, fine, measured delay ps, model delay ps): "
                  + ", ".join(map(str, rows)))
    assert not errs, "\n".join(errs)
    for tap, kk, meas, mdl in rows:
        assert abs(meas - mdl) <= max(ln.d) / 2 + 2, f"TAP {tap}: measured {meas} vs {mdl} ps"
