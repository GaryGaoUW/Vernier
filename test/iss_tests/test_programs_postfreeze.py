"""Post-freeze programs (programs/onewire_master, ws2812, spi_target,
tdc_pulse_measure) run in the golden ISS (test/iss), cycle by cycle.

Fast checks of the exact cycle timing that the cocotb tests (RTL + bus models)
only check against datasheet windows: pulse lengths in clk cycles, sample
points, FIFO word formats. The ISS has no TDC delay line, so TDC events are
injected (Vernier.inject_tdc_event) where the RTL would detect an edge.

Run from the project root:
    .venv/bin/python -m pytest test/iss_tests/test_programs_postfreeze.py -q
"""

from __future__ import annotations

import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "test"))

import vasm  # noqa: E402
from iss import Vernier  # noqa: E402
from iss.model import R_CTRL, R_FLAGS  # noqa: E402

SYSCLK = 50e6
CLK_NS = 20


def image(progs, defines=None):
    src = "\n".join((ROOT / "programs" / f"{p}.vasm").read_text() for p in progs)
    return vasm.image_dict(vasm.assemble(src, "+".join(progs), SYSCLK, defines))


class SpecVernier(Vernier):
    """ISS with one correction to match docs/spec.md section 12 and the RTL
    (src/vn_tdc.v: fine_word = valid ? fine_q : 0): "the TDCF read returns 0
    while not valid". The ISS (test/iss/model.py, MOV src 9/11) returns the
    stored word with only bit 15 cleared after a pop. Since fixed in the ISS
    (test/iss/model.py); the override is kept as a no-op guard. spi_target relies
    on the spec behaviour (its CS_N poll loop tests TDCF0 == 0)."""

    def step(self, inputs=None):
        for t in self.tdc:
            if not t["valid"]:
                t["word"] = 0
        return super().step(inputs)


class Bench:
    """ISS + board: uio pull-up bus with external open-drain pulls and
    push-pull drivers, ui_in driven directly. One step() = one clk edge."""

    def __init__(self, img):
        self.v = SpecVernier()
        self.ui = 0x20           # host CS_N idle high
        self.ext_low = 0         # uio pins pulled low from outside
        self.ext_drv = {}        # uio pin -> 0/1 push-pull from outside
        self.t = 0               # cycles since load finished
        v = self.v
        v.write_reg(R_CTRL, 0)
        self._step()
        for e in img["imem"]:
            v.write_imem(e["addr"], e["word"])
        for r in img["regs"]:
            v.write_reg(r["addr"], r["value"])
        self._step()
        for e in img.get("init", []):
            v.force_instr(e["lane"], e["word"])
            self._step()
            self._step()
        m = img["enable_mask"]
        v.write_reg(R_CTRL, m << 4)
        self._step()
        v.write_reg(R_CTRL, m)
        self._step()
        self.t = 0

    def bus(self) -> int:
        o = self.v.outputs
        low = (o["uio_oe"] & ~o["uio_out"]) | self.ext_low
        for p, val in self.ext_drv.items():
            if val == 0:
                low |= 1 << p
        return ~low & 0xFF

    def _step(self):
        self.v.step({"ui_in": self.ui, "uio_in": self.bus()})
        self.t += 1

    def run(self, n, hook=None):
        for _ in range(n):
            if hook:
                hook(self)
            self._step()


def edges(trace, bit):
    """[(cycle, new value)] of one bit in a list of samples."""
    out = []
    prev = (trace[0] >> bit) & 1
    for i, w in enumerate(trace):
        b = (w >> bit) & 1
        if b != prev:
            out.append((i, b))
            prev = b
    return out


def pulses(ev):
    """Durations (cycles) between consecutive edges: [(value, length)]."""
    return [(v, t1 - t0) for (t0, v), (t1, _) in zip(ev, ev[1:])]


# ---------------------------------------------------------------------------
# 1-Wire: slot timing in clk cycles, sample point, word format
# ---------------------------------------------------------------------------
OW_LANE, OW_PIN = 3, 4           # P12 = uio[4]
US = 50                          # clk per us


def ow_words(slots):
    """slots: list of (p0, p1, p2) -> TX words (5 slots per word, idle padded)."""
    slots = list(slots)
    while len(slots) % 5:
        slots.append((0, 0, 0))
    words = []
    for i in range(0, len(slots), 5):
        w = 0
        for k, (a, b, c) in enumerate(slots[i:i + 5]):
            w |= (a | b << 1 | c << 2) << (3 * k)
        words.append(w)
    return words


def test_onewire_slot_timing_and_sampling():
    b = Bench(image(["onewire_master"]))
    # write 1, write 0, read, idle, write 0
    slots = [(1, 0, 0), (1, 1, 0), (1, 0, 0), (0, 0, 0), (1, 1, 0)]
    (w,) = ow_words(slots)
    b.v.txf_push(OW_LANE, w)
    trace = []
    slave_low = []        # an external device pulls low 7..30 us into slot 2

    def hook(bb):
        t_slot = bb.t - t_first if t_first is not None else None
        bb.ext_low = (1 << OW_PIN) if t_slot is not None and \
            2 * 3400 + 7 * US <= t_slot < 2 * 3400 + 30 * US else 0
        trace.append(bb.bus())

    t_first = None
    for _ in range(20000):
        hook(b)
        b._step()
        if t_first is None and not (b.bus() >> OW_PIN) & 1:
            t_first = b.t
        if t_first is not None and b.t - t_first > 5 * 3400 + 100:
            break
    ev = edges(trace, OW_PIN)
    lows = [n for v, n in pulses(ev) if v == 0]
    # slot 0: 6 us low, slot 1: 62 us, slot 2: 6 us master + external 7..30 us
    # (line low 0..6, high 6..7, low 7..30), slot 4: 62 us
    assert lows == [6 * US, 62 * US, 6 * US, 23 * US, 62 * US], lows
    falls = [t for t, v in ev if v == 0]
    assert falls[1] - falls[0] == 68 * US and falls[2] - falls[1] == 68 * US
    rx = b.v.rxf_pop(OW_LANE)
    samples = [(rx >> (11 + k)) & 1 for k in range(5)]
    # sample at 10 us: write1 -> 1, write0 -> 0, read with device low -> 0, idle -> 1, write0 -> 0
    assert samples == [1, 0, 0, 1, 0], (hex(rx), samples)
    assert rx & 0x7FF == 0


def test_onewire_reset_presence_sequence():
    b = Bench(image(["onewire_master"]))
    slots = [(1, 1, 1)] * 8 + [(1, 0, 0)] + [(0, 0, 0)] * 8
    words = ow_words(slots)
    assert len(words) == 4
    for w in words:
        b.v.txf_push(OW_LANE, w)
    rel = {}
    trace = []

    def hook(bb):
        lvl = (bb.bus() >> OW_PIN) & 1
        if "fall" not in rel and lvl == 0:
            rel["fall"] = bb.t
        if "fall" in rel and "rise" not in rel and lvl == 1 and (bb.v.outputs["uio_oe"] >> OW_PIN) & 1 == 0:
            rel["rise"] = bb.t
        # device: presence pulse 30..150 us after the master releases the line
        if "rise" in rel and 30 * US <= bb.t - rel["rise"] < 150 * US:
            bb.ext_low = 1 << OW_PIN
        else:
            bb.ext_low = 0
        trace.append(bb.bus())

    b.run(20 * 68 * US, hook)
    assert rel["rise"] - rel["fall"] == 550 * US, rel
    rx = [b.v.rxf_pop(OW_LANE) for _ in range(4)]
    samples = [(w >> (11 + k)) & 1 for w in rx for k in range(5)]
    # slot 8 releases at 6 us, samples at 10 us (1); slot 9 samples 72 us after
    # the release: inside the presence pulse; slot 10 (140 us) too, then high
    assert samples[8] == 1 and samples[9:11] == [0, 0], samples
    assert all(s == 1 for s in samples[11:]), samples
    assert b.v.flags == 0


# ---------------------------------------------------------------------------
# WS2812: exact high/low times in clk cycles
# ---------------------------------------------------------------------------
WS_LANE, WS_PIN = 2, 4           # P4 = uo_out[4]


def ws_words(pixels):
    out = []
    for g, r, bl in pixels:
        out += [((g << 4) | (r >> 4)) << 4, (((r & 15) << 8) | bl) << 4]
    return out


@pytest.mark.parametrize("t123", [(10, 10, 11), (8, 8, 16)], ids=["ws2812b", "ws2812b_v5"])
def test_ws2812_bit_timing(t123):
    t1, t2, t3 = t123
    b = Bench(image(["ws2812"], {"T1": t1, "T2": t2, "T3": t3}))
    rng = random.Random(7)
    px = [(rng.randrange(256), rng.randrange(256), rng.randrange(256)) for _ in range(2)]
    words = ws_words(px)
    trace = []
    q = list(words)

    def hook(bb):
        if q and len(bb.v.lanes[WS_LANE].tx) < 4:
            bb.v.txf_push(WS_LANE, q.pop(0))
        trace.append(bb.v.outputs["uo_out"])

    b.run(48 * (t1 + t2 + t3) * 2 + 200, hook)
    ev = edges(trace, WS_PIN)
    ps = pulses(ev)
    bits = []
    div = 2
    for i in range(0, len(ps) - 1, 2):
        (vh, nh), (vl, nl) = ps[i], ps[i + 1]
        assert vh == 1 and vl == 0
        if nh == t1 * div:
            bits.append(0)
            assert nl == (t2 + t3) * div, (i, nl)
        else:
            assert nh == (t1 + t2) * div, (i, nh)
            bits.append(1)
            assert nl == t3 * div, (i, nl)
    bits.append(0 if ps[-1][1] == t1 * div else 1)
    exp = [(c >> (7 - k)) & 1 for p in px for c in p for k in range(8)]
    assert bits == exp
    assert (trace[-1] >> WS_PIN) & 1 == 0  # idle low after the frame


# ---------------------------------------------------------------------------
# SPI target: cycle-level mode-0 controller, CS_N abort via injected TDC event
# ---------------------------------------------------------------------------
SPI_LANE = 0
SCK, MOSI, CS, MISO = 0, 1, 2, 3     # uio bits (P8..P11)
TDC_LAT = 6                          # cycles from a CS_N edge to `valid` (<= L + capture)


def spi_frame(b, mosi_bits, half, lead=8, lag=8, idle=20, tdc=True):
    """Clock `mosi_bits` (list of 0/1) through the target; returns MISO bits
    sampled at each rising edge and the cycle offsets of MISO changes."""
    miso = []
    seq = []   # (cycle, pin, value)
    t = 0
    seq.append((t, CS, 0))
    t += lead
    for i, m in enumerate(mosi_bits):
        seq.append((t - half // 2 if i else t - lead // 2, MOSI, m))
        seq.append((t, SCK, 1))
        seq.append((t + half, SCK, 0))
        t += 2 * half
    t += lag - half
    seq.append((t, CS, 1))
    end = t + idle
    seq.sort()
    rise_at = {c for c, p, v in seq if p == SCK and v == 1}
    cs_rise = t
    for c in range(end + 1):
        for cc, p, v in seq:
            if cc == c:
                b.ext_drv[p] = v
        if c in rise_at:
            miso.append((b.bus() >> MISO) & 1)
        if tdc and c == cs_rise + TDC_LAT:
            b.v.inject_tdc_event(0, b.v.tb, 0xC000 | 100)
        b._step()
    return miso


@pytest.mark.parametrize("half", [8, 10, 20])
def test_spi_target_full_duplex(half):
    b = Bench(image(["spi_target"]))
    b.ext_drv = {SCK: 0, MOSI: 0, CS: 1}
    b.run(20)
    rng = random.Random(half)
    for frame in range(3):
        n = rng.randrange(1, 4)
        tx = [rng.randrange(256) for _ in range(n)]
        rx = [rng.randrange(256) for _ in range(n)]
        for w in tx:
            b.v.txf_push(SPI_LANE, w << 8)
        b.run(2)
        bits = [(x >> (7 - k)) & 1 for x in rx for k in range(8)]
        miso = spi_frame(b, bits, half)
        got = [int("".join(map(str, miso[8 * i:8 * i + 8])), 2) for i in range(n)]
        assert got == tx, (half, frame, got, tx)
        words = [b.v.rxf_pop(SPI_LANE) for _ in range(len(b.v.lanes[SPI_LANE].rx))]
        assert [w & 0xFF for w in words] == rx, (half, frame, words, rx)
        assert all(w >> 8 == 0 for w in words)
        # MISO released while CS_N is high
        assert (b.v.outputs["uio_oe"] >> MISO) & 1 == 0
    assert b.v.flags == 0


def test_spi_target_abort_mid_byte():
    b = Bench(image(["spi_target"]))
    b.ext_drv = {SCK: 0, MOSI: 0, CS: 1}
    b.run(20)
    b.v.txf_push(SPI_LANE, 0xA5 << 8)
    b.v.txf_push(SPI_LANE, 0x3C << 8)
    b.run(2)
    # 8 + 3 bits, then CS_N high: byte 2 aborted
    bits = [(0x81 >> (7 - k)) & 1 for k in range(8)] + [1, 1, 0]
    miso = spi_frame(b, bits, 10)
    assert int("".join(map(str, miso[:8])), 2) == 0xA5 and miso[8:] == [0, 0, 1]
    assert len(b.v.lanes[SPI_LANE].rx) == 1 and b.v.rxf_pop(SPI_LANE) == 0x81
    # next frame starts with a fresh TX word, byte aligned
    b.v.txf_push(SPI_LANE, 0x5A << 8)
    b.run(2)
    miso = spi_frame(b, [(0xF0 >> (7 - k)) & 1 for k in range(8)], 10)
    assert int("".join(map(str, miso)), 2) == 0x5A
    w = b.v.rxf_pop(SPI_LANE)
    assert w & 0xFF == 0xF0 and w >> 8 == 0b110, hex(w)   # partial bits in [15:8]


def test_spi_target_underrun_fill():
    b = Bench(image(["spi_target"]))
    b.ext_drv = {SCK: 0, MOSI: 0, CS: 1}
    b.run(20)
    miso = spi_frame(b, [1] * 16, 10)
    assert miso == [0] * 16
    assert [b.v.rxf_pop(SPI_LANE) for _ in range(2)] == [0xFF, 0xFF]


# ---------------------------------------------------------------------------
# TDC pulse measurement: word format and coarse difference
# ---------------------------------------------------------------------------
def test_tdc_pulse_measure_words():
    b = Bench(image(["tdc_pulse_measure"]))
    b.run(10)
    rng = random.Random(3)
    for _ in range(5):
        c0 = rng.randrange(65536)
        dc = rng.randrange(1, 3000)
        fr, ff = rng.randrange(1, 384), rng.randrange(1, 384)
        b.v.inject_tdc_event(1, c0, 0x4000 | fr)
        b.run(12)
        b.v.inject_tdc_event(1, (c0 + dc) & 0xFFFF, ff)
        b.run(12)
        got = [b.v.rxf_pop(1) for _ in range(3)]
        b.run(2)
        assert got == [0xC000 | fr, dc, 0x8000 | ff], got
    assert b.v.flags & 0x3000 == 0
