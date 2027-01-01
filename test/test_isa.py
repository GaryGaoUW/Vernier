# SPDX-License-Identifier: Apache-2.0
"""ISA conformance: DUT vs. golden ISS (test/iss), cycle-by-cycle lockstep.

Run:  cd test && make COCOTB_TEST_MODULES=test_isa
Env:  ISA_SEED          base seed for random programs (default: time based, printed)
      ISA_RANDOM_N      number of random programs (default 50; 400 with ISA_LONG=1)
      ISA_RANDOM_CYCLES cycles per random program after enable (default 2000;
                        4000 with ISA_LONG=1)
      ISA_LONG          1 = long run (defaults above), e.g. nightly
      ISA_GEN           random generator: v2 (default, coverage-directed,
                        test/harness/isa_gen.py) or v1 (iss.programs.random_program)
      ISA_PROGRAM       run only random program index i (reproduce one failure)
      ISA_COV_MIN       fail test_isa_random if functional coverage (%) is below this
      ISA_COV_STEM      report file name stem (default isa_random_<gen>)
      VERNIER_HOST_K    expected host-write latency K (overrides HOST_WRITE_LATENCY)

Functional coverage (test/coverage/isa_cov.py) is sampled from the ISS during the
lockstep; test_isa_random writes test/sim_build/coverage/isa_random_<gen>.{json,md}
and the directed tests write isa_directed.{json,md}. scripts/coverage.sh wraps this.

How lockstep works
------------------
* Every clk cycle is driven from Python (`Lockstep.tick`): inputs are set right after
  a falling edge, the ISS is stepped once for the rising edge that follows, and at the
  next falling edge the DUT outputs uo_out[6:0], uio_out, uio_oe are compared with the
  ISS outputs. uo_out[7] (MISO) is not compared.
* uio input of the ISS = resolved pin bus (pull-up, 0 wins), computed from the ISS's
  own outputs and the external open-drain pull-downs (tb.ext_pull_low).
* Host access uses a private, cycle-locked SPI bit-bang (mode 0, f_SCK = f_clk/10).
  tools/vernier (Device + CocotbTransport) cannot be used here because the ISS must
  be stepped in the same cycle loop; swap is not needed.
* Host write latency K: a word written over SPI is committed in the ISS at the edge
  K cycles after the edge that samples SCK=1 for the last bit of that word. K is
  measured once (`test_00_calibrate_host_latency`) by matching the DUT pin trace of
  two trivial programs against ISS replays for every K, and must be identical for both;
  afterwards it is a constant used for every program (all enables, forced
  instructions and host writes during a run). Any inconsistency shows up as a pin or
  register mismatch.
* Programs are configured with all lanes disabled, then a single CTRL write
  (EN|RESTART|TB_RST|DIV_RST) starts them. At the end CTRL.EN=0 is written and global,
  lane (PC/X/Y/config), TDC registers and RX FIFOs are read back and compared.
"""

from __future__ import annotations

import os
import random
import sys
import time
from collections import deque
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

sys.path.insert(0, str(Path(__file__).resolve().parent))
# test/coverage holds plain modules (not a package: the name would shadow coverage.py)
sys.path.insert(0, str(Path(__file__).resolve().parent / "coverage"))

from iss import LaneCfg, Vernier, ctrl, isa, lane_base, tdc_base  # noqa: E402
from iss.model import R_CTRL, R_FLAGS, R_OWNER_HI, R_TB  # noqa: E402
from iss.programs import DIRECTED, Program  # noqa: E402
from isa_cov import IsaCoverage, coverage_iss  # noqa: E402
from harness.isa_gen import program_list  # noqa: E402

COV_DIR = Path(__file__).resolve().parent / "sim_build" / "coverage"
_DIRECTED_COV = IsaCoverage("directed")

SPI_HALF = 5          # clk cycles per SCK half period (f_SCK = f_clk / 10)
CS_BIT, MOSI_BIT, SCK_BIT, MISO_BIT = 5, 6, 7, 7
HOST_WRITE_LATENCY = 3   # calibrated against src/ RTL (first run of test_00)
K_SEARCH = range(0, 120)
_STATE: dict = {"K": None}


class Mismatch(AssertionError):
    pass


def _val(sig):
    v = sig.value
    try:
        return v.to_unsigned()
    except (ValueError, AttributeError):
        try:
            return int(v)
        except ValueError:
            return None


class Lockstep:
    def __init__(self, dut, iss: Vernier, K: int, compare: bool = True):
        self.dut = dut
        self.iss = iss
        self.K = K
        self.compare = compare
        self.cycle = 0
        self.ui_low = 0          # ui_in bits 0..4 and 6 (lane-only pins)
        self.ext_low = 0
        self.sched: dict[int, list] = {}
        self.rng = None
        self.activity = 0.0
        self.ext_activity = 0.0
        self.t_en = None
        self.history: deque = deque(maxlen=6)
        self.trace = None        # list -> record DUT outputs (calibration)
        self.inlog = None        # list -> record (ui, ext_low)
        self.prog: Program | None = None
        self._last_ui = None
        self._last_ext = None

    # ------------------------------------------------------------- per cycle
    def _check(self):
        d = self.dut
        uo, uio, oe = _val(d.uo_out), _val(d.uio_out), _val(d.uio_oe)
        miso = (uo >> MISO_BIT) & 1 if uo is not None else 0
        if self.trace is not None:
            self.trace.append((None if uo is None else uo & 0x7F, uio, oe))
        if self.compare:
            e = self.iss.outputs
            got = {"uo_out[6:0]": None if uo is None else uo & 0x7F, "uio_out": uio,
                   "uio_oe": oe}
            exp = {"uo_out[6:0]": e["uo_out"] & 0x7F, "uio_out": e["uio_out"],
                   "uio_oe": e["uio_oe"]}
            bad = [k for k in got if got[k] != exp[k]]
            if bad:
                raise Mismatch(self.report(bad, exp, got))
        self.history.append((self.cycle, self.iss.outputs, self._lane_brief()))
        return miso

    def _lane_brief(self):
        return [(ln.pc, ln.x, ln.y) for ln in self.iss.lanes]

    async def tick(self, spi=None):
        miso = self._check()
        if self.rng is not None:
            for b in (0, 1, 2, 3, 4, 6):
                if self.rng.random() < self.activity:
                    self.ui_low ^= 1 << b
            for b in range(8):
                if self.rng.random() < self.ext_activity:
                    self.ext_low ^= 1 << b
        cs, sck, mosi = spi if spi is not None else (1, 0, None)
        ui = self.ui_low & 0x1F
        bit6 = (self.ui_low >> 6) & 1 if mosi is None else mosi
        ui |= (cs << CS_BIT) | (bit6 << MOSI_BIT) | (sck << SCK_BIT)
        if ui != self._last_ui:
            self.dut.ui_in.value = ui
            self._last_ui = ui
        if self.ext_low != self._last_ext:
            self.dut.ext_pull_low.value = self.ext_low
            self._last_ext = self.ext_low
        for fn in self.sched.pop(self.cycle, ()):
            fn()
        o = self.iss.outputs
        bus = ~((o["uio_oe"] & ~o["uio_out"]) | self.ext_low) & 0xFF
        if self.inlog is not None:
            self.inlog.append((ui, self.ext_low))
        await FallingEdge(self.dut.clk)
        self.iss.step({"ui_in": ui, "uio_in": bus})
        self.cycle += 1
        return miso

    async def idle(self, n):
        for _ in range(n):
            await self.tick()

    # ------------------------------------------------------------- SPI
    async def xfer(self, tx: bytes, ops=()) -> tuple[bytes, dict]:
        """ops: [(bit_index, fn)] -> fn runs (ISS host op queued) for the edge
        K cycles after the edge sampling SCK=1 of that bit. Returns (rx, rise_cycles)."""
        bits = [(b >> (7 - i)) & 1 for b in tx for i in range(8)]
        want = {}
        for bi, fn in ops:
            want.setdefault(bi, []).append(fn)
        rises = {}
        for _ in range(SPI_HALF):
            await self.tick((0, 0, bits[0]))
        rx = []
        for bi, bit in enumerate(bits):
            for _ in range(SPI_HALF):
                await self.tick((0, 0, bit))
            r = self.cycle
            rises[bi] = r
            for fn in want.get(bi, ()):
                self.sched.setdefault(r + self.K, []).append(fn)
            rx.append(await self.tick((0, 1, bit)))
            for _ in range(SPI_HALF - 1):
                await self.tick((0, 1, bit))
        for _ in range(SPI_HALF):
            await self.tick((0, 0, 0))
        await self.idle(2 * SPI_HALF)
        while self.sched and max(self.sched) >= self.cycle:
            await self.tick()
        out = bytes(int("".join(str(b) for b in rx[i:i + 8]), 2) for i in range(0, len(rx), 8))
        return out, rises

    async def write_regs(self, addr: int, vals) -> int:
        tx = bytes([0x03, addr & 0xFF]) + b"".join((v & 0xFFFF).to_bytes(2, "big") for v in vals)
        ops = [(16 + 16 * (i + 1) - 1, (lambda a=(addr + i) & 0xFF, v=v: self.iss.write_reg(a, v)))
               for i, v in enumerate(vals)]
        _, rises = await self.xfer(tx, ops)
        return rises[len(tx) * 8 - 1] + self.K  # commit edge of the last word

    async def write_imem(self, addr: int, words):
        tx = bytes([0x01, addr & 0xFF]) + b"".join((w & 0xFFFFF).to_bytes(3, "big") for w in words)
        ops = [(16 + 24 * (i + 1) - 1, (lambda a=addr + i, w=w: self.iss.write_imem(a, w)))
               for i, w in enumerate(words)]
        await self.xfer(tx, ops)

    async def txf_write(self, lane: int, words):
        tx = bytes([0x05, lane]) + b"".join((w & 0xFFFF).to_bytes(2, "big") for w in words)
        ops = [(16 + 16 * (i + 1) - 1, (lambda w=w: self.iss.txf_push(lane, w)))
               for i, w in enumerate(words)]
        await self.xfer(tx, ops)

    async def read_regs(self, addr: int, n: int):
        exp = [self.iss.read_reg((addr + i) & 0xFF) for i in range(n)]
        rx, _ = await self.xfer(bytes([0x04, addr & 0xFF]) + bytes(2 * n))
        got = [int.from_bytes(rx[2 + 2 * i:4 + 2 * i], "big") for i in range(n)]
        return got, exp

    async def rxf_read(self, lane: int, n: int):
        exp = []
        # v1.2: pop at the first SCK rising edge of each word
        ops = [(16 + 16 * i, (lambda: exp.append(self.iss.rxf_pop(lane)))) for i in range(n)]
        rx, _ = await self.xfer(bytes([0x06, lane]) + bytes(2 * n), ops)
        got = [int.from_bytes(rx[2 + 2 * i:4 + 2 * i], "big") for i in range(n)]
        return got, exp

    # ------------------------------------------------------------- reporting
    def report(self, bad, exp, got) -> str:
        rel = f"enable{self.cycle - self.t_en:+d}" if self.t_en is not None else "before enable"
        lines = [f"LOCKSTEP MISMATCH at cycle {self.cycle} ({rel}), K={self.K}"
                 + (f", program {self.prog.name} {self.prog.seed_info}" if self.prog else "")]
        for k in bad:
            ev, gv = exp[k], got[k]
            lines.append(f"  {k}: expected 0x{ev:02x} got "
                         + ("X/Z" if gv is None else f"0x{gv:02x}"))
        lines.append("  ISS lane state after the last edge (last = last executed instr):")
        for ln in self.iss.lanes:
            c = ln.side_count, ln.side_en
            last = ""
            if ln.last:
                pc, w, kind = ln.last
                last = f"last @{pc}: {isa.disasm(w, *c)} [{kind}]"
            lines.append(
                f"   lane{ln.n} en={(self.iss.en >> ln.n) & 1} pc={ln.pc:2d} "
                f"next='{isa.disasm(self.iss.imem[ln.pc], *c)}' x={ln.x:04x} y={ln.y:04x} "
                f"isr={ln.isr:04x}/{ln.isr_cnt} osr={ln.osr:04x}/{ln.osr_cnt} dly={ln.delay} "
                f"stall={int(ln.stalled)} halt={int(ln.halted)} pin_out={ln.pin_out:04x} "
                f"pin_dir={ln.pin_dir:04x} {last}")
        lines.append(f"   evt={self.iss.evt:02x} tb={self.iss.tb:04x} "
                     f"owner={self.iss.owner_hi:04x}{self.iss.owner_lo:04x}")
        lines.append("  recent ISS outputs (cycle, outputs, [(pc,x,y)]):")
        for h in self.history:
            lines.append(f"   {h}")
        return "\n".join(lines)


# --------------------------------------------------------------------- setup

async def _start(dut):
    Clock(dut.clk, 20, unit="ns").start()


async def _reset(dut):
    dut.ena.value = 1
    dut.ui_in.value = 1 << CS_BIT
    if hasattr(dut, "uio_in_oe"):
        dut.uio_in_oe.value = 0
    dut.ext_pull_low.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)
    await FallingEdge(dut.clk)


async def new_harness(dut, K, compare=True, iss_cls=Vernier) -> Lockstep:
    await _reset(dut)
    h = Lockstep(dut, iss_cls(), K, compare)
    await h.idle(4)
    return h


async def load(h: Lockstep, p: Program):
    h.prog = p
    await h.write_imem(0, p.image())
    for n, cfg in sorted(p.lanes.items()):
        await h.write_regs(lane_base(n), cfg.regs_list(n))
    for a, v in p.globals_.items():
        await h.write_regs(a, [v])
    for n, words in sorted(p.tx.items()):
        if words:
            await h.txf_write(n, words)
    await h.idle(4)


async def run_program(dut, p: Program, K: int, log=None, iss_cls=Vernier):
    h = await new_harness(dut, K, iss_cls=iss_cls)
    await load(h, p)
    h.t_en = await h.write_regs(R_CTRL, [p.enable_value()])
    h.rng = random.Random(p.input_seed)
    h.activity, h.ext_activity = p.input_activity, p.ext_activity
    # (cycle, addr, [values]) register writes; v2 generator also uses
    # (cycle, ("txf", lane), [words]) and (cycle, ("rxf", lane), n_words)
    hw = sorted(p.host_writes, key=lambda e: e[0])
    diffs = []

    def cmp(what, got, exp, skip=()):
        for i, (g, e) in enumerate(zip(got, exp)):
            if i not in skip and g != e:
                diffs.append(f"  {what}[{i}]: expected 0x{e:04x} got 0x{g:04x}")

    while h.cycle - h.t_en < p.cycles:
        if hw and h.cycle - h.t_en >= hw[0][0]:
            t, a, vals = hw.pop(0)
            if isinstance(a, tuple) and a[0] == "txf":
                await h.txf_write(a[1], vals)
            elif isinstance(a, tuple):
                got, exp = await h.rxf_read(a[1], vals)
                cmp(f"mid-run rxf lane{a[1]} @+{t}", got, exp)
            else:
                await h.write_regs(a, vals)
        else:
            await h.tick()
    await h.write_regs(R_CTRL, [0])
    await h.idle(8)

    got, exp = await h.read_regs(0x00, 10)
    cmp("global 0x00", got, exp, skip=(R_TB,))
    for n in range(4):
        got, exp = await h.read_regs(lane_base(n), 12)
        cmp(f"lane{n} +", got, exp)
    for c in range(2):
        got, exp = await h.read_regs(tdc_base(c), 6)
        cmp(f"tdc{c} +", got, exp)
    for n in range(4):
        k = len(h.iss.lanes[n].rx) + 1
        got, exp = await h.rxf_read(n, k)
        cmp(f"rxf lane{n}", got, exp)
    got, exp = await h.read_regs(R_FLAGS, 1)
    cmp("FLAGS after RXF reads", got, exp)
    if diffs:
        raise Mismatch(f"END-STATE MISMATCH, program {p.name} {p.seed_info}, K={K}:\n"
                       + "\n".join(diffs) + "\nlane order: CLKDIV_INT, CLKDIV_FRAC, EXECCTRL,"
                       " SHIFTCTRL, PINCTRL0, PINCTRL1, START, PC, INSTR_HI, INSTR_LO, X, Y\n"
                       + p.listing())
    if log:
        ex = [ln.executed for ln in h.iss.lanes]
        log.info(f"{p.name}: {p.cycles} cycles in lockstep OK, executed per lane {ex}")


# --------------------------------------------------------------------- calibration

def _cal_programs():
    a = Program("cal_a")
    a.place(0, 0, ["set pins, 1", "set pins, 0 [2]", "set pins, 1 [5]", "set pins, 0"],
            LaneCfg(set_count=1))
    b = Program("cal_b")
    b.place(3, 24, ["set pindirs, 31", "set pins, 5 [1]", "set pins, 10", "set pins, 0 [3]"],
            LaneCfg(set_base=10, set_count=5, clkdiv_int=1, clkdiv_frac=128))
    b.globals_[R_OWNER_HI] = 0xFFFF
    return [a, b]


async def _measure_K(dut, p: Program, log) -> list[int]:
    h = await new_harness(dut, K=4, compare=True)
    await load(h, p)           # lanes disabled: K irrelevant, outputs stay 0
    snap = h.iss.clone()
    h.compare = False
    h.trace, h.inlog = [], []
    c0 = h.cycle
    _, rises = await h.xfer(bytes([0x03, R_CTRL]) + p.enable_value().to_bytes(2, "big"))
    r_rel = rises[31] - c0
    await h.idle(150)
    dut_trace = h.trace
    first = next((i for i, t in enumerate(dut_trace) if t != dut_trace[0]), None)
    log.info(f"{p.name}: DUT pins first change {first} cycles after CTRL transaction start, "
             f"last SCK rise at +{r_rel}")
    matches = []
    for K in K_SEARCH:
        v = snap.clone()
        ok = True
        for i, (ui, ext) in enumerate(h.inlog):
            o = v.outputs
            if (o["uo_out"] & 0x7F, o["uio_out"], o["uio_oe"]) != dut_trace[i]:
                ok = False
                break
            if i == r_rel + K:
                v.write_reg(R_CTRL, p.enable_value())
            bus = ~((o["uio_oe"] & ~o["uio_out"]) | ext) & 0xFF
            v.step({"ui_in": ui, "uio_in": bus})
        if ok:
            matches.append(K)
    return matches


async def get_K(dut, log) -> int:
    if _STATE["K"] is None:
        await _calibrate(dut, log)
    return _STATE["K"]


async def _calibrate(dut, log):
    found = []
    for p in _cal_programs():
        m = await _measure_K(dut, p, log)
        log.info(f"{p.name}: K candidates {m}")
        assert len(m) == 1, f"{p.name}: host write latency not uniquely determined: {m}"
        found.append(m[0])
    assert len(set(found)) == 1, f"host write latency differs between programs: {found}"
    K = found[0]
    expect = os.environ.get("VERNIER_HOST_K", HOST_WRITE_LATENCY)
    if expect is not None:
        assert K == int(expect), f"calibrated K={K} != fixed constant {expect}"
    log.info(f"Host write latency K = {K} cycles after the last SCK-rise sampling edge"
             f" (set HOST_WRITE_LATENCY = {K} to freeze it)")
    _STATE["K"] = K


# --------------------------------------------------------------------- tests

@cocotb.test()
async def test_00_calibrate_host_latency(dut):
    await _start(dut)
    _STATE["K"] = None
    await _calibrate(dut, dut._log)


def _directed(mk):
    async def t(dut):
        await _start(dut)
        K = await get_K(dut, dut._log)
        p = mk()
        dut._log.info("program:\n" + p.listing())
        await run_program(dut, p, K, dut._log, iss_cls=coverage_iss(_DIRECTED_COV))
        _DIRECTED_COV.write(COV_DIR, "isa_directed", {"programs": "iss.programs.DIRECTED"})
    name = f"test_isa_{mk.__name__[2:]}"
    t.__name__ = t.__qualname__ = name
    return name, cocotb.test(name=name)(t)


for _mk in DIRECTED:
    _name, _t = _directed(_mk)
    globals()[_name] = _t
del _mk, _name, _t


@cocotb.test()
async def test_isa_random(dut):
    await _start(dut)
    K = await get_K(dut, dut._log)
    long_run = os.environ.get("ISA_LONG", "0") not in ("", "0")
    seed = int(os.environ.get("ISA_SEED", int(time.time()) % 100000))
    n = int(os.environ.get("ISA_RANDOM_N", 400 if long_run else 50))
    cycles = int(os.environ.get("ISA_RANDOM_CYCLES", 4000 if long_run else 2000))
    gen = os.environ.get("ISA_GEN", "v2")
    only = os.environ.get("ISA_PROGRAM")
    t_gen = time.time()
    if only is not None:
        progs = [(int(only), program_list(gen, seed, n, cycles, upto=int(only))[-1])]
    else:
        progs = list(enumerate(program_list(gen, seed, n, cycles)))
    t_gen = time.time() - t_gen
    dut._log.info(f"random ISA programs: ISA_GEN={gen} ISA_SEED={seed} N={n} cycles={cycles} "
                  f"(reproduce one: ISA_GEN={gen} ISA_SEED={seed} ISA_PROGRAM=<i>)")
    cov = IsaCoverage(f"random gen={gen}")
    iss_cls = coverage_iss(cov)
    failures = []
    t0 = time.time()
    for i, p in progs:
        p.seed_info = f"ISA_GEN={gen} ISA_SEED={seed} ISA_PROGRAM={i}"
        try:
            await run_program(dut, p, K, dut._log, iss_cls=iss_cls)
        except Mismatch as e:
            failures.append(str(e))
            dut._log.error(str(e).split("\n")[0])
    meta = {"gen": gen, "seed": seed, "N": len(progs), "cycles": cycles,
            "failed": len(failures), "gen_s": round(t_gen, 1), "wall_s": round(time.time() - t0, 1)}
    pj, pm = cov.write(COV_DIR, os.environ.get("ISA_COV_STEM", f"isa_random_{gen}"), meta)
    dut._log.info("\n" + cov.table(" ".join(f"{k}={v}" for k, v in meta.items()))
                  + f"\nreport: {pm}")
    if failures:
        raise Mismatch(f"{len(failures)}/{len(progs)} random programs failed; first:\n"
                       + failures[0])
    cmin = os.environ.get("ISA_COV_MIN")
    if cmin is not None and only is None:
        pct = cov.summary()["percent"]
        assert pct >= float(cmin), f"ISA functional coverage {pct} % < ISA_COV_MIN={cmin} %"


class _MutantIss(Vernier):
    """ISS with a deliberate bug: 'add x, imm' adds imm+1 (harness self-check)."""

    def _execute(self, ln, w, ctx, forced):
        o = super()._execute(ln, w, ctx, forced)
        if (w >> 16) == isa.OP_ALU and ((w >> 8) & 7) == 2 and o.kind == "done":
            o.regs["x"] = (o.regs["x"] + 1) & 0xFFFF
        return o


@cocotb.test()
async def test_isa_harness_detects_faults(dut):
    """The lockstep must fail for a wrong K and for a mutated ISS (non-vacuity check)."""
    from iss.programs import p_divider, p_set_alu
    await _start(dut)
    K = await get_K(dut, dut._log)
    for what, coro in (("K+1", run_program(dut, p_divider(), K + 1)),
                       ("K-1", run_program(dut, p_divider(), K - 1)),
                       ("mutant ALU", run_program(dut, p_set_alu(), K, iss_cls=_MutantIss))):
        try:
            await coro
        except Mismatch as e:
            dut._log.info(f"{what}: detected as expected: {str(e).splitlines()[0]}")
        else:
            raise AssertionError(f"lockstep did not detect the injected fault ({what})")
