# SPDX-License-Identifier: Apache-2.0
"""Sub-clock pulse-width measurement: programs/tdc_pulse_measure.vasm (lane 1,
TDC channel 1 on uio[5] = P13) with pulses whose widths and phases are not
multiples of the 20 ns clock (ps-resolution Timer stimulus).

Flow (host side only, through the SPI host port):
  1. Calibrate tau: channel 1 on the clk/2 source (SRC 5), freeze, snapshot;
     tools/calib.taps_per_period -> tau = T / taps per period.
  2. Load the program (its .init pops the event the calibration left pending),
     clear FLAGS.TDC1_OVR from the calibration.
  3. For every pulse read 3 RX words (rise fine, dC, fall fine) and compute
     width = dC * T - LUT[fine_fall] + LUT[fine_rise], LUT = nominal_lut(tau).
The expected width is the stimulus itself (the time between the two uio_in
edges that the test drives), not a model of the delay line.

Needs the behavioural delay cells (-DVERNIER_BEHAV, the RTL default of
test/Makefile). Error bound with uniform taps (default): tau (quantisation
of two edges) plus the tau estimate error times the fine-code difference;
checked as |error| <= 1.5 tau. With +vn_dnl (every tap 70..130 % of
nominal) the nominal LUT ignores the per-tap widths and the error is
dominated by INL; a code-density LUT (tools/calib.density) would be needed,
which needs thousands of random-phase edges (too slow over the host port in
simulation). The test then only checks that the coarse count is right
(|error| < T / 4) and logs the error.

Run: cd test && make COCOTB_TEST_MODULES=test_proto_tdc_measure SIM_BUILD=sim_build/tm
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from calib import decode_fine_word, nominal_lut, taps_per_period, transitions  # noqa: E402
from vernier import regs as R  # noqa: E402

from models.pins import UioBus, UioPushPull, now_ps  # noqa: E402
from proto_common import assemble, bringup, wait_ns  # noqa: E402

DNL = "vn_dnl" in cocotb.plusargs
LANE = 1
CH = 1
PIN = 5                       # uio[5] = P13 = TDC SRC 13
T_PS = 20_000


def tctrl(src, en=1, owner=LANE, freeze=0, rise=1, fall=1, glitch=0):
    return (src | (en << 4) | (owner << 5) | (freeze << 7) | (rise << 8) | (fall << 9)
            | (glitch << 10))


async def calibrate_tau(host) -> float:
    """tau (ps) of channel CH from a frozen clk/2 snapshot (spec 6.3)."""
    await host.write_reg(R.tdc_addr(CH, "WINDOW"), 383)
    await host.write_reg(R.tdc_addr(CH, "TCTRL"), tctrl(5))
    await host.write_reg(R.tdc_addr(CH, "TCTRL"), tctrl(5, freeze=1))
    await host.write_reg(R.tdc_addr(CH, "TCTRL"), tctrl(7, freeze=1))
    snap = await host._locked(host.d.tdc_snapshot, CH)
    tr = transitions(snap)
    tpp = taps_per_period(snap)
    return T_PS / tpp, tpp, tr


async def pulse(drv, t_rise_ps: int, width_ps: int) -> None:
    await Timer(t_rise_ps - now_ps(), unit="ps")
    drv.set(1)
    await Timer(width_ps, unit="ps")
    drv.set(0)


@cocotb.test()
async def test_tdc_pulse_width(dut):
    """40 pulses, widths 250 ns .. 20 us and phases at random ps offsets:
    measured width within tau + tau-error * |fine difference| of the stimulus."""
    rng = random.Random(0x7D)
    host = await bringup(dut)
    bus = UioBus.get(dut)
    bus.release_all()
    drv = UioPushPull(dut, PIN)
    drv.set(0)
    tau, tpp, tr = await calibrate_tau(host)
    dut._log.info(f"calibration: clk/2 snapshot transition at {tr}, taps/period {tpp:.1f}, "
                  f"tau = {tau:.2f} ps")
    await host.load(assemble("tdc_pulse_measure"))
    await host.write_reg(0x03, 1 << (12 + CH))           # clear TDC1_OVR (W1C)
    await wait_ns(1000)
    lut = nominal_lut(tau)
    errs = []
    widths = ([rng.randint(250_000, 2_000_000) for _ in range(30)]
              + [rng.randint(2_000_000, 20_000_000) for _ in range(10)])
    for i, w in enumerate(widths):
        t0 = now_ps() + 200_000 + rng.randrange(T_PS)
        await pulse(drv, t0, w)
        await wait_ns(600)
        words = await host.rxf_read(LANE, 3)
        fr, dc, ff = decode_fine_word(words[0]), words[1], decode_fine_word(words[2])
        assert fr["valid"] and fr["pol"] == 1 and not fr["nofine"] and not fr["glitch"], (i, words)
        assert ff["valid"] and ff["pol"] == 0 and not ff["nofine"] and not ff["glitch"], (i, words)
        meas = dc * T_PS - lut[ff["fine"]] + lut[fr["fine"]]
        errs.append(meas - w)
        bound = T_PS / 4 if DNL else 1.5 * tau
        assert abs(meas - w) <= bound, (
            f"pulse {i}: width {w} ps, measured {meas:.1f} ps (dC {dc}, fine rise {fr['fine']}, "
            f"fall {ff['fine']}), error {meas - w:+.1f} ps > {bound:.1f} ps")
    assert await host.rx_empty(LANE)
    await host.check_flags_clean()
    flags = await host.read1(0x03)
    assert not flags & (1 << (12 + CH)), f"TDC{CH}_OVR set: {flags:04x}"
    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
    dut._log.info(f"{len(widths)} pulses {min(widths) / 1000:.1f} ns .. {max(widths) / 1000:.1f} ns: "
                  f"error {min(errs):+.1f} .. {max(errs):+.1f} ps, rms {rms:.1f} ps "
                  f"(tau {tau:.2f} ps, clock period {T_PS} ps{', +vn_dnl' if DNL else ''})")
