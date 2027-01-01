# SPDX-License-Identifier: Apache-2.0
"""TDC tests (docs/spec.md v1.2 sections 3.3, 5.2, 5.6, 6; docs/plan.md 3.3).

Needs the behavioural delay cells (-DVERNIER_BEHAV, the RTL default of
test/Makefile). Run from test/:

    make COCOTB_TEST_MODULES=test_tdc
    make COCOTB_TEST_MODULES=test_tdc COCOTB_PLUSARGS=+vn_dnl   # random tap delays

Golden model: every expected fine word comes from a Python model of spec 6
(tap i shows the source value D_i before the sample, D_i = cumulative delay
of buffers 0..i; stage-2 = stage-1 one cycle later; majority bubble filter;
event table of 6.2). The per-instance delays are read from the behavioural
cells (real `d`, rounded to the 1 ps time precision), so the model is exact
with or without +vn_dnl.

Internal probes (hierarchical names; used only where the host port cannot
observe something cycle by cycle): the internal TB register (to map sim time
to TB), the channel's ev_strobe/last_* (to log every event, including those
the 1-deep pending register drops), stage-1 flops (bubble injection).
Every spec-visible result is also checked through the host port.
"""

from __future__ import annotations

import bisect
import math
import random
import sys
from pathlib import Path
from typing import List, Optional, Tuple

import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer
from cocotb.types import LogicArray
from cocotb.utils import get_sim_time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from calib import DensityCalibration, nominal_lut, taps_per_period, transitions  # noqa: E402
from vasm import assemble, assemble_file  # noqa: E402
from vernier import regs as R  # noqa: E402
from vernier.sim import setup  # noqa: E402

T = 20000          # clock period, ps
NTAPS = 384
SEED = 0x7DC
DNL = "vn_dnl" in cocotb.plusargs

F_VALID, F_POL, F_GLITCH, F_NOFINE = 1 << 15, 1 << 14, 1 << 13, 1 << 12


def now_ps() -> int:
    return int(get_sim_time(unit="ps"))


def fw(fine=0, pol=0, glitch=0, nofine=0) -> int:
    return F_VALID | (pol << 14) | (glitch << 13) | (nofine << 12) | fine


def fstr(w) -> str:
    if w is None:
        return "none"
    return (f"{w:04x}(fine={w & 511} pol={(w >> 14) & 1}"
            f"{' G' if w & F_GLITCH else ''}{' NF' if w & F_NOFINE else ''})")


# ---------------------------------------------------------------------------
# Pin drivers. ui_in is also written by the SPI transport (read-modify-write),
# so ui_in edges are only placed while no host transaction is running.
# Background stimulus uses uio_in (a separate signal).
# ---------------------------------------------------------------------------
class Drive:
    def __init__(self, dut):
        self.dut = dut
        self.uio = ["z"] * 8

    def ui(self, bit: int, v: int) -> None:
        cur = LogicArray(self.dut.ui_in.value)
        cur[bit] = v
        self.dut.ui_in.value = cur

    def uio_set(self, bit: int, v) -> None:
        self.uio[bit] = str(v)
        self.dut.uio_in.value = LogicArray("".join(reversed(self.uio)))


# ---------------------------------------------------------------------------
# Spec-6 golden model
# ---------------------------------------------------------------------------
def tdc_handle(dut, ch):
    return dut.user_project.g_tdc[ch].u_tdc


def line_delays(dut, ch) -> List[int]:
    """Per-buffer delays in ps (buffer i drives tap i)."""
    h = tdc_handle(dut, ch)
    d = [h.tdc_b0.d.value] + [h.g_line[i].tdc_b.d.value for i in range(1, NTAPS)]
    return [int(round(float(x) * 1000)) for x in d]


class Wave:
    """Piecewise-constant source waveform (times in ps)."""

    def __init__(self, v0: int):
        self.v0 = v0
        self.t: List[int] = []
        self.v: List[int] = []

    def add(self, t: int, v: int) -> None:
        assert not self.t or t > self.t[-1], "waveform times must increase"
        if (self.v[-1] if self.v else self.v0) != v:
            self.t.append(t)
            self.v.append(v)

    def at(self, t: float) -> int:
        """Value just before time t (a change exactly at t is not yet visible)."""
        i = bisect.bisect_left(self.t, t)
        return self.v[i - 1] if i else self.v0

    def changes_in(self, a: float, b: float) -> bool:
        return bisect.bisect_left(self.t, b) > bisect.bisect_right(self.t, a)

    def touches(self, t: float) -> bool:
        i = bisect.bisect_left(self.t, t)
        return i < len(self.t) and self.t[i] == t


def majority(s: List[int]) -> List[int]:
    m = [s[0]]
    for i in range(1, len(s) - 1):
        m.append(1 if s[i - 1] + s[i] + s[i + 1] >= 2 else 0)
    m.append(s[-1])
    return m


class LineModel:
    def __init__(self, delays: List[int]):
        self.d = delays
        self.D: List[int] = []
        acc = 0
        for x in delays:
            acc += x
            self.D.append(acc)

    # taps per clock period: number of taps whose delay is below T
    @property
    def taps_per_period(self) -> int:
        return bisect.bisect_left(self.D, T)

    @property
    def w_safe(self) -> int:
        """Largest window with no false glitch from an edge of the previous
        cycle: the edge is at least D_0 old there, so it sits beyond tap
        #(D_i < T + D_0) - 1."""
        return bisect.bisect_left(self.D, T + self.D[0]) - 1

    def fine_of(self, delta: float) -> int:
        """Fine code of an isolated edge delta ps before the sample."""
        return bisect.bisect_left(self.D, delta)

    def taps(self, wave: Wave, ts: int) -> Tuple[List[int], bool]:
        amb = any(wave.touches(ts - D) for D in self.D)
        return [wave.at(ts - D) for D in self.D], amb

    def detect(self, te: int) -> Tuple[int, int]:
        """Single edge at te: (sample time E at which stage-1 captures it, fine)."""
        n = (te + self.D[0]) // T + 1
        E = n * T
        if E - te - self.D[0] == 0:
            E += T
        return E, self.fine_of(E - te)

    def safe(self, delta: int, margin: int = 2) -> bool:
        """delta (and delta + T) are not within `margin` ps of a tap boundary."""
        for x in (delta, delta + T):
            i = bisect.bisect_left(self.D, x)
            for j in (i - 1, i):
                if 0 <= j < NTAPS and abs(self.D[j] - x) < margin:
                    return False
        return True


def spec_event(m: List[int], m0_prev: int, W: int, rise=1, fall=1, glitch=1) -> Optional[int]:
    """Spec 6.2 event table. Returns the 16-bit fine word or None."""
    k = None
    for i in range(1, min(W, NTAPS - 1) + 1):
        if m[i] != m[0]:
            k = i
            break
    if m[0] != m0_prev:
        if not (rise if m[0] else fall):
            return None
        return fw(0, m[0], 0, 1) if k is None else fw(k, m[0])
    if k is not None and glitch:
        return fw(k, m[k], 1, 0)
    return None


def model_events(line: LineModel, wave: Wave, t0: int, t1: int, W: int, rise=1, fall=1,
                 glitch=1) -> List[Tuple[int, int, bool]]:
    """All spec-6.2 events for stage-1 samples at clock edges in (t0, t1].
    Returns (sample time E, fine word, ambiguous)."""
    out = []
    n0 = t0 // T + 1
    span = line.D[-1] + 2
    m0_prev = wave.at(n0 * T - T - line.D[0])
    for n in range(n0, t1 // T + 1):
        E = n * T
        if not wave.changes_in(E - span - T, E):
            m0_prev = wave.at(E - line.D[0])
            continue
        s, amb = line.taps(wave, E)
        m = majority(s)
        ev = spec_event(m, m0_prev, W, rise, fall, glitch)
        if ev is not None:
            out.append((E, ev, amb))
        m0_prev = m[0]
    return out


# ---------------------------------------------------------------------------
# Bench
# ---------------------------------------------------------------------------
class Bench:
    def __init__(self, dut, d, ch=0):
        self.dut, self.d = dut, d
        self.drv = Drive(dut)
        self.lines = [LineModel(line_delays(dut, c)) for c in range(2)]
        self.tb_ref: Optional[Tuple[int, int]] = None

    async def sync_tb(self):
        """Map sim time to the internal TB register (no TB_RST in these tests)."""
        await RisingEdge(self.dut.clk)
        await ReadOnly()
        t = now_ps()
        assert t % T == 0, f"clock edges not on a {T} ps grid (t={t})"
        self.tb_ref = (t, int(self.dut.user_project.tb.value))
        await Timer(1, unit="ps")

    def tb_at(self, E: int) -> int:
        t, v = self.tb_ref
        return (v + (E - t) // T) % 65536

    def E_of(self, coarse: int, t_ev: int) -> int:
        """Clock edge at or before t_ev at which TB took the value `coarse`."""
        g = t_ev // T * T
        return g - ((self.tb_at(g) - coarse) % 65536) * T

    async def tdc(self, ch, src, en=1, owner=0, freeze=0, rise=1, fall=1, glitch=1, window=383):
        tctrl = (src | (en << 4) | (owner << 5) | (freeze << 7) | (rise << 8) | (fall << 9)
                 | (glitch << 10))
        await self.d.write_reg(R.tdc_addr(ch, "TCTRL"), [tctrl, window])
        # spec v1.4 6.2: events are suppressed for 7 clk after EN rises
        await ClockCycles(self.dut.clk, 8)

    async def last(self, ch) -> Tuple[int, int]:
        c, f = await self.d.read_reg(R.tdc_addr(ch, "LAST_C"), 2)
        return c, f

    async def counts(self, ch) -> Tuple[int, int]:
        e, g = await self.d.read_reg(R.tdc_addr(ch, "EVCOUNT"), 2)
        return e, g

    async def edge_at(self, te: int, setter) -> None:
        dt = te - now_ps()
        assert dt > 0, f"edge time {te} already passed (now {now_ps()})"
        await Timer(dt, unit="ps")
        setter()

    async def force(self, lane, word):
        await self.d.write_reg(R.lane_addr(lane, "INSTR_HI"), [(word >> 16) & 0xF, word & 0xFFFF])


async def bench(dut, check_miso=False) -> Bench:
    # the clock is (re)started by setup(): start it on the T grid so that clock
    # edges are at multiples of T in every test of a module run
    # pins left over by the previous test of the module: all low / released
    # (writes are deferred, so let them land before reset() reads ui_in)
    dut.ui_in.value = 1 << 5
    dut.uio_in.value = LogicArray("Z" * 8)
    await Timer(T - now_ps() % T, unit="ps")
    d, t, chk = await setup(dut, check_miso=check_miso)
    b = Bench(dut, d)
    await b.sync_tb()
    if DNL:
        for c in range(2):
            dd = b.lines[c].d
            assert max(dd) - min(dd) > 20, "+vn_dnl given but tap delays look uniform"
    return b


class EvMon:
    """Logs every detected event from the channel's internal ev_strobe/last_*
    (registered at the same edge), plus `valid` rising edges."""

    def __init__(self, dut, ch):
        self.h = tdc_handle(dut, ch)
        self.dut = dut
        self.events: List[Tuple[int, int, int]] = []   # (time, coarse, fine word)
        self.valid_rise: List[int] = []
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        prev_v = 0
        while True:
            await RisingEdge(self.dut.clk)
            await ReadOnly()
            if str(self.h.ev_strobe.value) == "1":
                self.events.append((now_ps(), int(self.h.last_coarse.value),
                                    int(self.h.last_fine.value)))
            v = 1 if str(self.h.valid.value) == "1" else 0
            if v and not prev_v:
                self.valid_rise.append(now_ps())
            prev_v = v

    def stop(self):
        self._task.cancel()


def mtag(b: Bench, ch: int) -> str:
    ln = b.lines[ch]
    return (f"[ch{ch} {'DNL' if DNL else 'uniform'}: tap {min(ln.d)}..{max(ln.d)} ps, "
            f"taps/period {ln.taps_per_period}, W_safe {ln.w_safe}]")


def compare_events(got, exp, tb_at, what):
    """got: EvMon events, exp: model events. Exact match except ambiguous samples."""
    errs = []
    if len(got) != len(exp):
        errs.append(f"{what}: {len(got)} events, model {len(exp)}")
    for i, (g, e) in enumerate(zip(got, exp)):
        _, gc, gf = g
        E, ef, amb = e
        if gc != tb_at(E):
            errs.append(f"{what} #{i}: coarse {gc} != TB at capture {tb_at(E)}")
        if gf != ef and not (amb and (gf & ~511) == (ef & ~511) and abs((gf & 511) - (ef & 511)) <= 1):
            errs.append(f"{what} #{i} (E={E}): fine {fstr(gf)} != model {fstr(ef)}")
        if len(errs) > 10:
            break
    return errs


# ===========================================================================
# Fine code accuracy, coarse, C, latency
# ===========================================================================
async def _accuracy(b: Bench, ch: int, src: int, setter, n: int, rng: random.Random, lo=100,
                    hi=19900):
    dut = b.dut
    ln = b.lines[ch]
    await b.tdc(ch, src, glitch=0, window=383)
    await ClockCycles(dut.clk, 4)
    v = 0
    recs = []
    errs = []
    for i in range(n):
        while True:
            delta = rng.randint(lo, hi)
            if ln.safe(delta):
                break
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        te = nxt - delta
        await b.edge_at(te, lambda vv=v: setter(vv))
        E, k = ln.detect(te)
        await ClockCycles(dut.clk, 8)
        c, f = await b.last(ch)
        exp = fw(k, v)
        if f & ~511 != exp & ~511 or abs((f & 511) - k) > 1:
            errs.append(f"edge {i} delta={delta} ps pol={v}: LAST_F {fstr(f)} expected {fstr(exp)}")
        if c != b.tb_at(E):
            errs.append(f"edge {i}: LAST_C {c} != TB after capture edge {b.tb_at(E)}")
        recs.append((te, delta, c, f, E, k))
    e, g = await b.counts(ch)
    assert not errs, "\n".join(errs[:15])
    assert (e, g) == (n, 0), f"EVCOUNT/GLCOUNT {(e, g)}, expected {(n, 0)}"
    return recs


@cocotb.test()
async def test_fine_accuracy(dut):
    """Spec 6.2: fine = taps between edge and sampling edge, pol, coarse = TB after
    the capture edge. ch0 on ui_in[0] (SRC 0), ch1 on uio_in[3] (SRC 11).
    Also: monotonic in offset, delta-t from (coarse, fine) within 1 tap, C, L."""
    b = await bench(dut)
    rng = random.Random(SEED)
    b.drv.uio_set(3, 0)
    res = {}
    for ch, src, setter, n in ((0, 0, lambda v: b.drv.ui(0, v), 120),
                               (1, 11, lambda v: b.drv.uio_set(3, v), 40)):
        recs = await _accuracy(b, ch, src, setter, n, rng)
        ln = b.lines[ch]
        exact = sum(1 for r in recs if (r[3] & 511) == r[5])
        # monotonic: edges captured in the first sample (delta > D_0)
        mono = sorted((r[1], r[3] & 511) for r in recs if r[1] > ln.D[0])
        bad = [(a, bb) for a, bb in zip(mono, mono[1:]) if bb[1] < a[1]]
        assert not bad, f"ch{ch}: fine not monotonic in offset: {bad[:5]}"
        # time reconstruction with the true per-tap LUT: Delta in [D_(k-1), D_k)
        cal_err = []
        for te, delta, c, f, E, k in recs:
            kk = f & 511
            lo_d = ln.D[kk - 1] if kk else 0
            mid = (lo_d + ln.D[kk]) / 2
            cal_err.append(abs((E - mid) - te))
        # with a nominal tau (uniform line): t = coarse*T - fine*tau + C
        tau = sum(ln.d) / NTAPS
        Cs = []
        for te, delta, c, f, E, k in recs:
            Cs.append(((te - (c * T - (f & 511) * tau)) % (65536 * T)))
        spread = max(Cs) - min(Cs)
        # delta-t between consecutive edges
        dt_err = []
        for r0, r1 in zip(recs, recs[1:]):
            dc = (r1[2] - r0[2]) % 65536
            est = dc * T - ((r1[3] & 511) - (r0[3] & 511)) * tau
            dt_err.append(abs(est - (r1[0] - r0[0])))
        t_tb0 = b.tb_ref[0] - b.tb_ref[1] * T  # time at which TB became 0
        C_mean = sum(Cs) / len(Cs)
        res[ch] = (exact, len(recs), spread, max(dt_err), C_mean, t_tb0, max(cal_err), tau)
        dut._log.info(f"{mtag(b, ch)} exact {exact}/{len(recs)}, C spread {spread:.1f} ps, "
                      f"max |dt err| {max(dt_err):.1f} ps (tau {tau:.1f}), "
                      f"C = {C_mean:.1f} ps = t(TB:=0) {t_tb0} {C_mean - t_tb0:+.1f} ps; "
                      f"max |t err| with true LUT {max(cal_err):.1f} ps")
        assert exact == len(recs), f"ch{ch}: {len(recs) - exact} fine codes off by one"
        if not DNL:
            assert spread < tau + 2, f"ch{ch}: C not constant (spread {spread:.1f} ps)"
            assert max(dt_err) < tau + 2, f"ch{ch}: delta-t error {max(dt_err):.1f} ps > 1 tap"
        assert max(cal_err) <= max(ln.d) / 2 + 1

    # Latency L: stage-1 capture edge -> pending valid (internal probe).
    # Pop the pending event first (lane 0 owns ch0) so that valid can rise.
    await b.force(0, I_MOV_F0)
    mon = EvMon(dut, 0)
    await ClockCycles(dut.clk, 2)
    nxt = (now_ps() // T + 3) * T
    te = nxt - 5000
    await b.edge_at(te, lambda: b.drv.ui(0, 0 if int(dut.ui_in.value[0]) else 1))
    E, _ = b.lines[0].detect(te)
    await ClockCycles(dut.clk, 10)
    mon.stop()
    assert len(mon.valid_rise) == 1 and mon.valid_rise[0] > E, \
        f"pending valid: rises at {mon.valid_rise}, capture edge {E}"
    L = (mon.valid_rise[0] - E) // T
    ev_L = (mon.events[0][0] - E) // T
    dut._log.info(f"latency: capture edge -> valid = {L} clk, -> LAST_*/EVCOUNT strobe = {ev_L} clk")
    assert L <= 6, f"spec 6.2: L <= 6, got {L}"


# ===========================================================================
# DNL line: monotonic, no missing / duplicate events
# ===========================================================================
@cocotb.test()
async def test_dnl_monotonic_no_missing(dut):
    """With +vn_dnl (random 70..130 % tap delays) fine stays monotonic in the
    edge offset and every edge gives exactly one event. Also runs on a uniform
    line (then it is a plain regression)."""
    b = await bench(dut)
    rng = random.Random(SEED + 1)
    ln = b.lines[0]
    W = ln.w_safe
    await b.tdc(0, 0, glitch=1, window=W)
    mon = EvMon(dut, 0)
    wave = Wave(0)
    t_start = now_ps()
    v = 0
    n = 300
    deltas = []
    t_next = (now_ps() // T + 4) * T
    for i in range(n):
        while True:
            delta = rng.randint(ln.D[0] + 3, T - 3)
            if ln.safe(delta):
                break
        te = t_next - delta
        v ^= 1
        await b.edge_at(te, lambda vv=v: b.drv.ui(0, vv))
        wave.add(te, v)
        deltas.append(delta)
        t_next += T * rng.randint(2, 6)
    await ClockCycles(dut.clk, 10)
    mon.stop()
    exp = model_events(ln, wave, t_start, now_ps(), W)
    errs = compare_events(mon.events, exp, b.tb_at, "dnl")
    e, g = await b.counts(0)
    assert not errs, "\n".join(errs)
    assert (e, g) == (n, 0), f"EVCOUNT/GLCOUNT {(e, g)}, expected ({n}, 0)"
    pairs = sorted(zip(deltas, [ev[2] & 511 for ev in mon.events]))
    bad = [(a, c) for a, c in zip(pairs, pairs[1:]) if c[1] < a[1]]
    assert not bad, f"fine not monotonic: {bad[:5]}"
    nf = sum(1 for ev in mon.events if ev[2] & F_NOFINE)
    dut._log.info(f"{mtag(b, 0)} {n} edges, {len(mon.events)} events, nofine {nf}, "
                  f"fine range {pairs[0][1]}..{pairs[-1][1]}")


# ===========================================================================
# One event per edge
# ===========================================================================
@cocotb.test()
async def test_one_event_per_edge(dut):
    """1000 random edges (1..5 cycles apart, random phase) with W = taps/period:
    EVCOUNT == 1000, GLCOUNT == 0 although an edge stays in the 384-tap line
    for more than one period. Events match the spec model one to one."""
    b = await bench(dut)
    rng = random.Random(SEED + 2)
    ln = b.lines[0]
    W = ln.w_safe
    await b.tdc(0, 0, glitch=1, window=W)
    mon = EvMon(dut, 0)
    wave = Wave(0)
    t_start = now_ps()
    v, n = 0, 1000
    last_E = 0
    t_win = (now_ps() // T + 4) * T
    while len(wave.t) < n:
        delta = rng.randint(50, T - 50)
        te = t_win - delta
        E, _ = ln.detect(te)
        if not ln.safe(E - te) or E <= last_E or te <= now_ps():
            t_win += T
            continue
        v ^= 1
        await b.edge_at(te, lambda vv=v: b.drv.ui(0, vv))
        wave.add(te, v)
        last_E = E
        t_win += T * rng.randint(1, 5)
    await ClockCycles(dut.clk, 10)
    mon.stop()
    exp = model_events(ln, wave, t_start, now_ps(), W)
    assert len(exp) == n and not any(e[1] & F_GLITCH for e in exp), "model: stimulus not as intended"
    errs = compare_events(mon.events, exp, b.tb_at, "edge")
    e, g = await b.counts(0)
    c, f = await b.last(0)
    assert not errs, "\n".join(errs)
    assert (e, g) == (n, 0), f"EVCOUNT/GLCOUNT {(e, g)}, expected ({n}, 0)"
    assert (c, f) == (b.tb_at(exp[-1][0]), exp[-1][1]), "LAST_C/LAST_F != last event"
    nf = sum(1 for x in exp if x[1] & F_NOFINE)
    dut._log.info(f"{mtag(b, 0)} W={W}: {n} edges -> {e} events, 0 glitches, {nf} nofine "
                  f"(edges within the last tap of the period)")


# ===========================================================================
# nofine / window
# ===========================================================================
@cocotb.test()
async def test_nofine_window(dut):
    """fine is the first differing tap in [1, W]; none -> fine 0 + nofine."""
    b = await bench(dut)
    ln = b.lines[0]
    v = 0
    for W, glitch, ks in ((60, 1, (5, 30, 59, 60, 61, 62, 100, 200)),
                          (0, 1, (3, 150)),
                          (1, 1, (1, 2)),
                          (511, 0, (10, 240))):
        await b.tdc(0, 0, glitch=glitch, window=W)
        for k in ks:
            # delta in the middle of code k
            delta = (ln.D[k - 1] + ln.D[k]) // 2
            assert ln.fine_of(delta) == k
            v ^= 1
            nxt = (now_ps() // T + 3) * T
            await b.edge_at(nxt - delta, lambda vv=v: b.drv.ui(0, vv))
            await ClockCycles(dut.clk, 8)
            c, f = await b.last(0)
            exp = fw(k, v) if 1 <= k <= min(W, NTAPS - 1) else fw(0, v, 0, 1)
            assert f == exp, f"W={W} k={k}: LAST_F {fstr(f)} expected {fstr(exp)}"
        e, g = await b.counts(0)
        assert g == 0, f"W={W}: unexpected glitch events ({g})"
        await b.tdc(0, 0, en=0, window=W)


# ===========================================================================
# Glitches
# ===========================================================================
async def _pulses(b, ln, rng, n, base, W, glitch, wave, widths=None):
    """n pulses away from `base` level, each fully inside one sample window."""
    out = []
    t_win = (now_ps() // T + 3) * T
    for i in range(n):
        while True:
            w = widths[i] if widths else rng.randint(3 * max(ln.d), 15000)
            d2 = rng.randint(3 * ln.D[0], T - w - 200)       # trailing edge before sample
            d1 = d2 + w
            if ln.safe(d1) and ln.safe(d2):
                break
        t1, t2 = t_win - d1, t_win - d2
        await b.edge_at(t1, lambda: b.drv.ui(0, 1 - base))
        wave.add(t1, 1 - base)
        await b.edge_at(t2, lambda: b.drv.ui(0, base))
        wave.add(t2, base)
        out.append((t_win, w, d2))
        t_win += T * rng.randint(2, 4)
    return out


@cocotb.test()
async def test_glitch(dut):
    """Spec 6.2: a pulse that starts and ends between two samples gives a glitch
    event (flag, pol = pulse level, fine = trailing edge), GLCOUNT counts them;
    GLITCH_EN=0 suppresses them; with W=383 (reset value) a single edge also
    yields a glitch one cycle later (spec note: glitch detection needs
    W <= taps per period)."""
    b = await bench(dut)
    rng = random.Random(SEED + 3)
    ln = b.lines[0]
    W = ln.w_safe
    log = []
    for glitch, base, n in ((1, 0, 40), (1, 1, 40), (0, 0, 20)):
        # set base level first (may itself be an edge event), then clear counters
        b.drv.ui(0, base)
        await ClockCycles(dut.clk, 30)
        await b.tdc(0, 0, en=0, glitch=glitch, window=W)
        await b.tdc(0, 0, en=1, glitch=glitch, window=W)
        # spec v1.4 6.2: EN 0->1 on a high pin reports no edge (7 clk blanking)
        await ClockCycles(dut.clk, 10)
        mon = EvMon(dut, 0)
        wave = Wave(base)
        t_start = now_ps()
        ps = await _pulses(b, ln, rng, n, base, W, glitch, wave)
        await ClockCycles(dut.clk, 10)
        mon.stop()
        exp = model_events(ln, wave, t_start, now_ps(), W, glitch=glitch)
        errs = compare_events(mon.events, exp, b.tb_at, f"glitch_en={glitch} base={base}")
        e, g = await b.counts(0)
        c, f = await b.last(0)
        assert not errs, "\n".join(errs)
        if glitch:
            assert len(exp) == n and all(x[1] & F_GLITCH and ((x[1] >> 14) & 1) == 1 - base
                                         for x in exp), "model: every pulse should be a glitch"
            # SPEC-AMBIGUITY: EVCOUNT = "events reported"; glitch events are events (6.2 table)
            assert (e, g) == (n, n), f"EVCOUNT/GLCOUNT {(e, g)} expected ({n}, {n})"
            assert f == exp[-1][1] and c == b.tb_at(exp[-1][0])
        else:
            assert (e, g) == (0, 0), f"GLITCH_EN=0: EVCOUNT/GLCOUNT {(e, g)}"
        log.append(f"glitch_en={glitch} base={base}: {n} pulses -> EVCOUNT {e} GLCOUNT {g}")

    # Single-tap pulse: removed by the bubble filter (no event at all)
    b.drv.ui(0, 0)
    await ClockCycles(dut.clk, 30)
    await b.tdc(0, 0, en=0, window=W)
    await b.tdc(0, 0, en=1, window=W)
    mon = EvMon(dut, 0)
    wave = Wave(0)
    t_start = now_ps()
    await _pulses(b, ln, rng, 5, 0, W, 1, wave, widths=[ln.d[100]] * 5)
    await ClockCycles(dut.clk, 10)
    mon.stop()
    exp = model_events(ln, wave, t_start, now_ps(), W)
    errs = compare_events(mon.events, exp, b.tb_at, "1-tap pulse")
    assert not errs, "\n".join(errs)
    log.append(f"1-tap pulses: {len(mon.events)} events (model {len(exp)})")

    # W = 383: an ordinary edge shows up again one period later -> glitch
    await b.tdc(0, 0, en=0, window=383)
    await b.tdc(0, 0, en=1, window=383)
    mon = EvMon(dut, 0)
    wave = Wave(0)
    t_start = now_ps()
    nxt = (now_ps() // T + 3) * T
    await b.edge_at(nxt - 2000, lambda: b.drv.ui(0, 1))
    wave.add(nxt - 2000, 1)
    await ClockCycles(dut.clk, 10)
    mon.stop()
    exp = model_events(ln, wave, t_start, now_ps(), 383)
    errs = compare_events(mon.events, exp, b.tb_at, "W=383 edge")
    e, g = await b.counts(0)
    assert not errs, "\n".join(errs)
    assert (e, g) == (2, 1), f"W=383 edge: EVCOUNT/GLCOUNT {(e, g)}, model: edge + false glitch"
    log.append(f"W=383 single edge: events {[fstr(x[2]) for x in mon.events]}")
    for s in log:
        dut._log.info(s)


# ===========================================================================
# Bubble filter
# ===========================================================================
@cocotb.test()
async def test_bubble_filter(dut):
    """Spec 6.1: m[i] = maj(s2[i-1], s2[i], s2[i+1]). A single flipped stage-1
    tap (deposited for one cycle) >= 3 taps from the edge does not change
    fine; all cases must match the majority rule exactly."""
    b = await bench(dut)
    ln = b.lines[0]
    h = tdc_handle(dut, 0)
    W = ln.w_safe
    await b.tdc(0, 0, glitch=0, window=W)
    k = 120
    delta = (ln.D[k - 1] + ln.D[k]) // 2
    v = 0
    # single bubbles away from the edge (no effect), next to it (moves the
    # edge by one tap, as the majority rule implies), and a 2-tap bubble
    # (not filtered: control that the injection works)
    cases = [(), (60,), (1,), (117,), (118,), (121,), (122,), (123,), (200,), (300,), (60, 61)]
    results = []
    for flips in cases:
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        await b.edge_at(nxt - delta, lambda vv=v: b.drv.ui(0, vv))
        await RisingEdge(dut.clk)          # capture edge E0
        await Timer(1000, unit="ps")
        if flips:
            s1 = LogicArray(h.tdc_s1.value)
            for j in flips:
                s1[j] = 1 - int(s1[j])
            h.tdc_s1.value = s1
        await ClockCycles(dut.clk, 8)
        c, f = await b.last(0)
        # spec 6.1/6.2 on the flipped sample: taps < k new (v), taps >= k old
        sm = [v if i < k else 1 - v for i in range(NTAPS)]
        for j in flips:
            sm[j] ^= 1
        m = majority(sm)
        exp_k = next(i for i in range(1, W + 1) if m[i] != m[0])
        results.append((flips, f & 511, exp_k))
        assert f == fw(exp_k, v), f"bubble at {flips}: LAST_F {fstr(f)}, expected fine {exp_k}"
        if len(flips) == 1 and abs(flips[0] - k) >= 3:
            assert exp_k == k, "single bubble away from the edge must not move fine"
    dut._log.info(f"bubble injections (taps -> fine): {results}")


# ===========================================================================
# RISE_EN / FALL_EN, EVCOUNT clear
# ===========================================================================
@cocotb.test()
async def test_rise_fall_filter(dut):
    b = await bench(dut)
    ln = b.lines[0]
    W = ln.w_safe
    for rise, fall in ((1, 1), (1, 0), (0, 1), (0, 0)):
        await b.tdc(0, 0, en=0, rise=rise, fall=fall, window=W)
        await b.tdc(0, 0, en=1, rise=rise, fall=fall, window=W)
        e, g = await b.counts(0)
        assert (e, g) == (0, 0), f"EVCOUNT/GLCOUNT not cleared on EN 0->1: {(e, g)}"
        pols = []
        v = int(dut.ui_in.value[0])
        for i in range(6):
            v ^= 1
            nxt = (now_ps() // T + 3) * T
            await b.edge_at(nxt - 7000, lambda vv=v: b.drv.ui(0, vv))
            await ClockCycles(dut.clk, 8)
            c, f = await b.last(0)
            if (v and rise) or (not v and fall):
                assert f == fw(ln.fine_of(7000), v), f"rise={rise} fall={fall}: {fstr(f)}"
                pols.append(v)
        e, g = await b.counts(0)
        assert e == len(pols) == 6 * (rise + fall) // 2 and g == 0, \
            f"rise={rise} fall={fall}: EVCOUNT {e}, expected {6 * (rise + fall) // 2}"


@cocotb.test()
async def test_counters_clear_and_wrap(dut):
    """EVCOUNT/GLCOUNT clear on EN 0->1, hold while EN=0, and wrap at 2^16."""
    b = await bench(dut)
    ln = b.lines[0]
    W = ln.w_safe
    rng = random.Random(SEED + 4)
    await b.tdc(0, 0, window=W)
    v = 0
    for i in range(6):                  # ends low: EN 1->0 is then not an edge
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        await b.edge_at(nxt - 9000, lambda vv=v: b.drv.ui(0, vv))
    wave = Wave(0)
    await _pulses(b, ln, rng, 3, 0, W, 1, wave)
    await ClockCycles(dut.clk, 8)
    assert await b.counts(0) == (9, 3)
    await b.tdc(0, 0, en=0, window=W)
    await ClockCycles(dut.clk, 8)
    assert await b.counts(0) == (9, 3), "counters must hold while EN=0"
    await b.tdc(0, 0, en=1, window=W)
    assert await b.counts(0) == (0, 0), "counters not cleared on EN 0->1"

    # wrap: 65536 real events would take hours in Icarus (~0.1 s per edge in
    # the 384-tap line), so the counters are deposited near the top (internal
    # probe) and then counted through the wrap by real events.
    top = dut.user_project
    await RisingEdge(dut.clk)
    await Timer(1000, unit="ps")
    top.evcnt[0].value = 0xFFFE
    top.glcnt[0].value = 0xFFFF
    await Timer(1000, unit="ps")
    assert await b.counts(0) == (0xFFFE, 0xFFFF), "deposit did not take"
    for i in range(4):
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        await b.edge_at(nxt - 9000, lambda vv=v: b.drv.ui(0, vv))
    wave = Wave(v)
    await _pulses(b, ln, rng, 2, v, W, 1, wave)
    await ClockCycles(dut.clk, 8)
    e, g = await b.counts(0)
    assert (e, g) == ((0xFFFE + 6) % 65536, (0xFFFF + 2) % 65536), f"wrap: {(e, g)}"


# ===========================================================================
# FREEZE + snapshot
# ===========================================================================
@cocotb.test()
async def test_freeze_snapshot(dut):
    """Spec 6.1/6.2/2: FREEZE holds stage-2, no events while frozen, the 48-byte
    TDC_SNAPSHOT (byte k bit j = tap 8k+j) is stable and equals the model
    thermometer pattern. Source: uio_in[2] toggling every clock at ~7 ns before
    the sampling edge (background, so it cannot collide with SPI on ui_in).
    The toggler only runs while needed: every edge costs ~0.1 s of Icarus time."""
    b = await bench(dut)
    ch = 1
    ln = b.lines[ch]
    W = ln.w_safe
    b.drv.uio_set(2, 0)
    await ClockCycles(dut.clk, 4)
    wave = Wave(0)
    delta = 7000
    while not ln.safe(delta):
        delta += 1
    state = {"v": 0, "n": 0}

    async def toggler(n=None):
        while n is None or n > 0:
            await RisingEdge(dut.clk)
            await Timer(T - delta, unit="ps")
            state["v"] ^= 1
            b.drv.uio_set(2, state["v"])
            wave.add(now_ps(), state["v"])
            state["n"] += 1
            if n is not None:
                n -= 1

    await b.tdc(ch, 10, window=W)
    await toggler(20)
    await ClockCycles(dut.clk, 6)
    c, f = await b.last(ch)
    assert f & ~(1 << 14) == fw(ln.fine_of(delta)), f"running: LAST_F {fstr(f)}"
    # FREEZE write (one 16-bit word, ~6.6 us); toggle only during its last ~1.5 us
    tctrl = 10 | (1 << 4) | (1 << 7) | (7 << 8)
    wr = cocotb.start_soon(b.d.write_reg(R.tdc_addr(ch, "TCTRL"), tctrl))
    await Timer(5000, unit="ns")
    tg = cocotb.start_soon(toggler())
    await wr
    await ClockCycles(dut.clk, 6)
    tg.cancel()
    await ClockCycles(dut.clk, 4)
    e1, _ = await b.counts(ch)
    snap1 = await b.d.tdc_snapshot(ch)
    await toggler(40)                             # activity while frozen
    await ClockCycles(dut.clk, 6)
    snap2 = await b.d.tdc_snapshot(ch)
    e2, _ = await b.counts(ch)
    raw = await b.d.tdc_snapshot_bytes(ch, 52)
    internal = LogicArray(tdc_handle(dut, ch).s2.value)
    assert e1 == e2, f"events counted while frozen: {e1} -> {e2}"
    assert snap1 == snap2, "snapshot changed while frozen"
    assert snap1 == [int(internal[i]) for i in range(NTAPS)], "snapshot != stage-2 (bit order)"
    assert raw[48:] == bytes(4), f"bytes after the 48th must read 0: {raw[48:].hex()}"
    assert list(raw[:48]) == [sum(snap1[8 * k + j] << j for j in range(8)) for k in range(48)]
    # model: the pattern equals the stage-1 sample of some clock edge while toggling
    cands = []
    for n in range(wave.t[0] // T, wave.t[-1] // T + 2):
        s_, amb = ln.taps(wave, n * T)
        if s_ == snap1:
            cands.append(n)
    tr = transitions(snap1, filt=False)
    assert cands, f"snapshot matches no model sample; transitions at {tr}"
    assert len(tr) >= 1, "frozen while toggling: the snapshot should hold transitions"
    dut._log.info(f"frozen snapshot: transitions at {tr} (model k={ln.fine_of(delta)}, "
                  f"k+period={ln.fine_of(delta + T)}), matches {len(cands)} model samples")
    await b.tdc(ch, 10, freeze=0, window=W)
    await toggler(12)
    await ClockCycles(dut.clk, 6)
    e3, _ = await b.counts(ch)
    assert e3 >= e2 + 10, f"events did not resume after FREEZE=0 ({e2} -> {e3})"


# ===========================================================================
# Overrun, owner, WAIT tdc, lane streaming
# ===========================================================================
def words(src: str) -> List[int]:
    return [w["word"] for w in assemble(".program t\n" + src).imem]


I_MOV_C0, I_PUSH, I_MOV_F0, _ = words("mov isr, tdcc0\npush\nmov isr, tdcf0\npush\n")


@cocotb.test()
async def test_overrun_and_owner(dut):
    """Spec 6.2: pending register is 1 deep, second event dropped + FLAGS.TDC0_OVR,
    LAST_* track the newest. Only the OWNER lane pops (MOV TDCF)."""
    b = await bench(dut)
    ln = b.lines[0]
    W = ln.w_safe
    await b.tdc(0, 0, owner=1, glitch=0, window=W)
    recs = []
    v = 0
    for delta in (3000, 11000):
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        await b.edge_at(nxt - delta, lambda vv=v: b.drv.ui(0, vv))
        E, k = ln.detect(nxt - delta)
        recs.append((b.tb_at(E), fw(k, v)))
        await ClockCycles(dut.clk, 6)
    flags = await b.d.read1(R.FLAGS)
    assert flags & (1 << 12), f"FLAGS.TDC0_OVR not set: {flags:04x}"
    assert not flags & (1 << 13), f"FLAGS.TDC1_OVR set: {flags:04x}"
    assert await b.last(0) == recs[1], "LAST_* must be the newest (dropped) event"
    assert await b.counts(0) == (2, 0)
    await b.d.write_reg(R.FLAGS, 1 << 12)
    assert not (await b.d.read1(R.FLAGS)) & (1 << 12), "TDC0_OVR not W1C"

    # lane 0 (not the owner): reads but does not pop
    for _ in range(2):
        for w in (I_MOV_C0, I_PUSH, I_MOV_F0, I_PUSH):
            await b.force(0, w)
    got0 = await b.d.rxf_read(0, 4)
    assert got0 == [recs[0][0], recs[0][1]] * 2, \
        f"non-owner: {[hex(x) for x in got0]}, expected first event {recs[0]} twice"
    # lane 1 (owner): pops
    for w in (I_MOV_C0, I_PUSH, I_MOV_F0, I_PUSH, I_MOV_F0, I_PUSH):
        await b.force(1, w)
    got1 = await b.d.rxf_read(1, 3)
    assert got1[:2] == [recs[0][0], recs[0][1]], f"owner read {[hex(x) for x in got1]}"
    assert got1[2] == 0x0000, f"after pop TDCF must be invalid (0), got {got1[2]:04x}"
    for w in (I_MOV_F0, I_PUSH):
        await b.force(0, w)
    assert await b.d.rxf_read(0, 1) == [0], "lane 0 still sees the popped event"
    flags = await b.d.read1(R.FLAGS)
    assert not flags & 0x3000, f"unexpected TDC overrun flags {flags:04x}"
    # new event after pop -> accepted (no overrun)
    nxt = (now_ps() // T + 3) * T
    await b.edge_at(nxt - 5000, lambda: b.drv.ui(0, 1))
    E, k = ln.detect(nxt - 5000)
    await ClockCycles(dut.clk, 6)
    for w in (I_MOV_C0, I_PUSH, I_MOV_F0, I_PUSH):
        await b.force(1, w)
    assert await b.d.rxf_read(1, 2) == [b.tb_at(E), fw(k, 1)]
    assert not (await b.d.read1(R.FLAGS)) & 0x3000


TDC_STREAM = """
.program tdc_stream
.wrap_target
    wait 1 tdc 1
    mov isr, tdcc1
    push
    mov isr, tdcf1
    push
.wrap
.lane 2
.tdc 1 src=13 owner=2 window={W} en=1 glitch=0
"""


@cocotb.test()
async def test_wait_tdc_stream(dut):
    """WAIT 1 tdc 1 + MOV TDCC1/TDCF1 streaming through lane 2's RX FIFO
    (assembled with vasm, loaded with the loader): FIFO words equal LAST_C /
    LAST_F and the model; the stream program pops (no overrun); the lane is
    stalled on WAIT between events."""
    b = await bench(dut)
    ln = b.lines[1]
    rng = random.Random(SEED + 5)
    b.drv.uio_set(5, 0)
    await ClockCycles(dut.clk, 4)
    img = assemble(TDC_STREAM.format(W=ln.w_safe))
    await b.d.load({"imem": img.imem, "regs": img.regs, "enable_mask": img.enable_mask})
    v = 0
    for i in range(20):
        delta = rng.randint(200, 19800)
        while not ln.safe(delta):
            delta += 1
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        await b.edge_at(nxt - delta, lambda vv=v: b.drv.uio_set(5, vv))
        E, k = ln.detect(nxt - delta)
        await ClockCycles(dut.clk, 12)
        last = await b.last(1)
        pc = await b.d.read1(R.lane_addr(2, "PC"))
        fifo = await b.d.rxf_read(2, 2)
        exp = (b.tb_at(E), fw(k, v))
        assert tuple(fifo) == last == exp, \
            f"edge {i}: FIFO {[hex(x) for x in fifo]} LAST {[hex(x) for x in last]} model {exp}"
        assert pc & 0x1F == 0 and pc & (1 << 8), f"lane 2 should stall on WAIT at PC 0: {pc:04x}"
    flags = await b.d.read1(R.FLAGS)
    assert not flags & 0x3000, f"overrun in streaming: {flags:04x}"


@cocotb.test()
async def test_tdc_stream_program(dut):
    """programs/tdc_stream.vasm itself (channel 0 on uio_in[0], lane 0): the
    two RX FIFO words per edge equal the model's (coarse, fine word)."""
    b = await bench(dut)
    ln = b.lines[0]
    rng = random.Random(SEED + 6)
    b.drv.uio_set(0, 0)
    await ClockCycles(dut.clk, 4)
    path = Path(__file__).resolve().parents[1] / "programs" / "tdc_stream.vasm"
    img = assemble_file(str(path), 50e6, {"WINDOW": ln.w_safe})
    await b.d.load({"imem": img.imem, "regs": img.regs, "enable_mask": img.enable_mask})
    v = 0
    for i in range(10):
        delta = rng.randint(200, 19800)
        while not ln.safe(delta):
            delta += 1
        v ^= 1
        nxt = (now_ps() // T + 3) * T
        await b.edge_at(nxt - delta, lambda vv=v: b.drv.uio_set(0, vv))
        E, k = ln.detect(nxt - delta)
        await ClockCycles(dut.clk, 12)
        fifo = await b.d.rxf_read(0, 2)
        exp = (b.tb_at(E), fw(k, v))
        assert tuple(fifo) == exp, f"edge {i}: FIFO {[hex(x) for x in fifo]} model {exp}"
    flags = await b.d.read1(R.FLAGS)
    assert not flags & 0x3000, f"overrun in streaming: {flags:04x}"


# ===========================================================================
# Calibration sources
# ===========================================================================
@cocotb.test()
async def test_clk2_period(dut):
    """SRC=5 (clk/2 toggle): one edge event per clock with fine = taps per
    period; a frozen snapshot gives taps/period via tools/calib.period.
    NOTE (spec 6.3 claims "transitions spaced one period"): with 384 taps and
    a period of 244 taps only one transition fits in the line; checked here."""
    b = await bench(dut)
    ln = b.lines[0]
    tctrl = lambda src, frz: src | (1 << 4) | (frz << 7) | (3 << 8)   # GLITCH_EN=0
    # (every clk/2 edge costs ~0.1 s of Icarus time: keep it running only
    # from the start until the freeze, then switch to SRC 7 = constant 0)
    await b.d.write_reg(R.TDC0_WINDOW, 383)
    await b.d.write_reg(R.TDC0_TCTRL, tctrl(5, 0))
    await b.d.write_reg(R.TDC0_TCTRL, tctrl(5, 1))
    await b.d.write_reg(R.TDC0_TCTRL, tctrl(7, 1))
    await ClockCycles(dut.clk, 6)
    e, g = await b.counts(0)
    assert e > 300 and g == 0, f"clk/2: expected ~1 edge event per clk, EVCOUNT {e} GLCOUNT {g}"
    c, f = await b.last(0)
    k = ln.fine_of(T)
    assert f & ~(1 << 14) == fw(k), f"clk/2 fine {fstr(f)}, model {k}"
    snap = await b.d.tdc_snapshot(0)
    tr = transitions(snap)
    tpp = taps_per_period(snap)
    true_tpp = T / (ln.D[k - 1] / k)  # taps per period from the mean delay of the first k taps
    dut._log.info(f"{mtag(b, 0)} clk/2: LAST_F {fstr(f)}; snapshot transitions {tr}; "
                  f"taps/period (calib.period) {tpp:.1f}, true {true_tpp:.1f}")
    assert len(tr) == 1, f"expected exactly one transition in 384 taps, got {tr}"
    assert abs(tpp - true_tpp) <= 1.0
    assert abs(tr[0] - k) <= 0, f"transition at {tr[0]}, model {k}"


async def _ro_run(b: Bench, ch: int, cycles: int, W: int):
    """Run the ring oscillator into channel `ch` for `cycles` clocks.
    Returns (EvMon events, RO toggle times seen at the TDC input)."""
    dut = b.dut
    ro_t: List[int] = []
    ro = dut.user_project.ro_out

    async def watch():
        while True:
            await ro.value_change
            ro_t.append(now_ps())

    await b.tdc(ch, 6, en=0, glitch=0, window=W)
    await b.d.write_reg(R.RO, 1)
    await ClockCycles(dut.clk, 20)       # let the start-up settle
    await b.tdc(ch, 6, en=1, glitch=0, window=W)
    await ClockCycles(dut.clk, 4)
    v_start = int(ro.value)
    w = cocotb.start_soon(watch())
    mon = EvMon(dut, ch)
    t_start = now_ps()
    await ClockCycles(dut.clk, cycles)
    w.cancel()
    t_stop = now_ps()
    await ClockCycles(dut.clk, 8)
    mon.stop()
    await b.d.write_reg(R.RO, 0)
    wave = Wave(v_start)
    for t in ro_t:
        wave.add(t, 1 - wave.at(t + 1))
    # events whose capture edge E is in (t_start + 2T, t_stop]: the line then
    # only holds RO history recorded in `wave`
    got = [e for e in mon.events if t_start + 2 * T < b.E_of(e[1], e[0]) <= t_stop]
    return got, ro_t, wave, t_start, t_stop


@cocotb.test()
async def test_ro_events(dut):
    """SRC=6: the ring oscillator runs, every RO edge gives one event that
    matches the model, and the fine codes spread across the window."""
    b = await bench(dut)
    ln = b.lines[0]
    W = ln.w_safe
    got, ro_t, wave, t0, t1 = await _ro_run(b, 0, 500, W)
    assert len(ro_t) > 250, f"ring oscillator: only {len(ro_t)} edges in 500 clk"
    periods = [b_ - a for a, b_ in zip(ro_t, ro_t[1:])]
    exp = [e for e in model_events(ln, wave, t0, t1, W) if e[0] > t0 + 2 * T]
    errs = compare_events(got, exp, b.tb_at, "RO")
    codes = [e[2] & 511 for e in got if not e[2] & F_NOFINE]
    dut._log.info(f"RO half-period {min(periods)}..{max(periods)} ps; {len(ro_t)} edges, "
                  f"{len(got)} events ({len(got) - len(codes)} nofine); fine {min(codes)}..{max(codes)}, "
                  f"{len(set(codes))} codes")
    assert not errs, "\n".join(errs)
    assert min(codes) <= 20 and max(codes) >= ln.taps_per_period - 20 and len(set(codes)) > 150


@cocotb.test()
async def test_calib_density_sim(dut):
    """Code-density calibration (tools/calib.density) on RTL data from the ring
    oscillator: the LUT recovers the behavioural per-tap delays. With +vn_dnl
    the calibrated LUT beats the nominal-tau LUT."""
    b = await bench(dut)
    ln = b.lines[0]
    W = ln.w_safe
    # W=383 + GLITCH_EN=0: every edge gets a fine code (with W = taps/period the
    # edges in the partial top bin come out as nofine and are lost, which
    # biases all widths by that fraction of T)
    got, ro_t, wave, t0, t1 = await _ro_run(b, 0, 3800, 383)
    words_ = [e[2] for e in got if not e[2] & (F_GLITCH | F_NOFINE)]
    cal = DensityCalibration.from_fine_words(words_, T, base_ps=ln.D[0])
    lo, hi = cal.lo, cal.hi
    # true bin centres for full codes lo..hi-1
    err_cal = [abs(cal.lut_ps[k] - (ln.D[k - 1] + ln.d[k] / 2)) for k in range(lo, hi)]
    tau = sum(ln.d[:hi]) / hi
    nom = nominal_lut(tau)
    err_nom = [abs(nom[k] - (ln.D[k - 1] + ln.d[k] / 2)) for k in range(lo, hi)]
    werr = [abs(cal.widths_ps[k] - ln.d[k]) for k in range(lo, hi)]
    dut._log.info(f"{mtag(b, 0)} density: {len(words_)} edges, codes {lo}..{hi}, "
                  f"taps/period {cal.taps_per_period:.1f}; width err max {max(werr):.1f} ps "
                  f"rms {math.sqrt(sum(x * x for x in werr) / len(werr)):.1f} ps; LUT err max "
                  f"{max(err_cal):.1f} ps (nominal tau {tau:.1f}: {max(err_nom):.1f} ps); "
                  f"DNL {min(cal.dnl()):+.2f}..{max(cal.dnl()):+.2f} LSB, "
                  f"INL {min(cal.inl()):+.2f}..{max(cal.inl()):+.2f} LSB")
    assert len(words_) > 1900
    assert lo == 1 and abs(hi - ln.fine_of(T + ln.D[0])) <= 1
    # RO phases form a lattice with ~10 ps pitch: cumulative error ~ 1 pitch
    assert max(err_cal) < 25, f"calibrated LUT error {max(err_cal):.1f} ps"
    if DNL:
        assert max(err_nom) > 2 * max(err_cal), "calibration does not beat nominal tau"
