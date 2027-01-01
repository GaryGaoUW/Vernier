# SPDX-License-Identifier: Apache-2.0
"""Host-port fuzz test (docs/spec.md v1.6 sections 2, 3, 5.9, 12).

Random SPI transactions of every command (WRITE_IMEM, WRITE_REG, READ_REG,
TXF_WRITE, RXF_READ, TDC_SNAPSHOT, unknown CMDs), each cut by a CS_N abort at a
random bit position with probability P_ABORT, at random SCK rates
(f_SCK <= f_clk/10, i.e. half period >= 100 ns), random CS_N setup/hold/high
times and random SCK phase against clk. Every MISO bit is compared.

Reference model
---------------
* Transaction framing (spec 2) is modelled here bit by bit (`Reference.apply`):
  CMD/ARG, 16/24-bit words that commit only when complete, register address
  wrap 0xFF -> 0x00, IMEM address mod 32, first read word fetched after ARG,
  RXF pop at the first SCK rising edge of a word (empty -> 0 + RXUNF), TDC
  snapshot bytes after the 48th read 0, unknown CMD -> nothing happens, MISO 0.
* Register, FIFO, flag and forced-instruction semantics (spec 3, 5.9) come
  from the golden ISS (test/iss), stepped after every committed word. All lanes
  stay disabled (CTRL.EN is always written 0), so the ISS does not need
  cycle-lock with the DUT.
* Forced instructions (INSTR_HI/INSTR_LO) are random but never read pins or TB
  (those depend on the SPI pins and the time of the commit): every other
  opcode/sub-encoding is used, including ones that stall (discarded) and illegal
  ones (halt + FLAGS.HALT).
* TDC: ui_in[4:0] carry a fixed random pattern. TCTRL writes only enable a
  channel on a static source (ui_in[0..4] or constant 0) and never change SRC,
  EN and FREEZE in a way that creates an edge, so no events are expected
  (EVCOUNT/GLCOUNT/LAST_* stay 0) and a snapshot shows 48 bytes of the source
  level (0 while EN=0, held while FREEZE=1).
* RO[0] (ring oscillator enable) is always written 0: a running ring oscillator
  makes the event-driven simulation about 100x slower (test_tdc.py covers it).
* IMEM cannot be read (v1.5): IMEM writes use the trace words of
  tools/vernier/trace.py and the final IMEM is checked by execution (trace.run).

End checks: all 256 register addresses (TB skipped), every RX FIFO drained and
compared, FLAGS, then the IMEM trace run. MISO protocol checks (vernier.sim
MisoChecker) run throughout.

Env:  HOST_FUZZ_SEED  seed (default 0xF022, printed)
      HOST_FUZZ_N     number of transactions (default 250)
Run:  cd test && make COCOTB_TEST_MODULES=test_host_fuzz
Cost: ~250 transactions, about 12 ms simulated, about 1 min wall clock (Icarus).
"""

from __future__ import annotations

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ClockCycles, Timer
from cocotb.types import LogicArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from iss import Vernier, isa  # noqa: E402
from iss.model import L_INSTR_LO, R_CTRL, R_RO, R_TB, T_TCTRL  # noqa: E402
from vernier import regs as R  # noqa: E402
from vernier import trace as T  # noqa: E402
from vernier.sim import CLK_NS, setup  # noqa: E402

P_ABORT = 0.3
KNOWN_CMDS = (R.CMD_WRITE_IMEM, R.CMD_WRITE_REG, R.CMD_READ_REG, R.CMD_TXF_WRITE,
              R.CMD_RXF_READ, R.CMD_TDC_SNAPSHOT)
TDC_STATIC_SRC = (0, 1, 2, 3, 4, 7)   # ui_in[0..4] (held constant) and constant 0


# ---------------------------------------------------------------------------
# forced instructions that do not depend on pins or TB
# ---------------------------------------------------------------------------
def safe_forced(rng: random.Random) -> int:
    sd = rng.randrange(32)
    k = rng.choices(["jmp", "wait", "in", "out", "pp", "mov", "evt", "set", "alu", "illegal"],
                    weights=[8, 6, 6, 8, 10, 12, 8, 8, 6, 5])[0]
    if k == "jmp":
        cond = rng.choice([0, 1, 2, 3, 4, 5, 7])          # not 6 (pin)
        return isa.word(isa.OP_JMP, (cond << 8) | rng.randrange(64), sd)
    if k == "wait":
        if rng.random() < 0.5:                            # evt
            return isa.word(isa.OP_WAIT, (rng.randrange(2) << 10) | (2 << 7) | rng.randrange(16), sd)
        return isa.word(isa.OP_WAIT, (rng.randrange(2) << 10) | (3 << 7) | rng.randrange(16), sd)
    if k == "in":                                         # not pins (0), not tb (4)
        return isa.word(isa.OP_IN, (rng.choice([1, 2, 3, 6, 7]) << 8) | rng.randrange(32), sd)
    if k == "out":
        return isa.word(isa.OP_OUT, (rng.randrange(8) << 8) | rng.randrange(32), sd)
    if k == "pp":
        return isa.word(isa.OP_PUSHPULL, (rng.randrange(8) << 8), sd)
    if k == "mov":                                        # not pins (0), not tb (7)
        src = rng.choice([1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12])
        return isa.word(isa.OP_MOV, (rng.randrange(7) << 8) | (rng.randrange(3) << 6) | src, sd)
    if k == "evt":
        return isa.word(isa.OP_EVT, (rng.randrange(4) << 9) | rng.randrange(8), sd)
    if k == "set":
        return isa.word(isa.OP_SET, (rng.choice([0, 1, 2, 4]) << 8) | rng.randrange(32), sd)
    if k == "alu":
        return isa.word(isa.OP_ALU, (rng.randrange(6) << 8) | rng.randrange(32), sd)
    return rng.choice([
        isa.word(rng.randint(9, 15), rng.randrange(0x800), sd),
        isa.word(isa.OP_MOV, (7 << 8) | 1, sd),
        isa.word(isa.OP_SET, (3 << 8), sd),
        isa.word(isa.OP_ALU, (6 << 8), sd),
    ])


# ---------------------------------------------------------------------------
class Reference:
    """Spec 2 framing + ISS state. `apply` returns the expected MISO bits and a
    parallel list of compare flags (False for TB read bits)."""

    def __init__(self, ui_static: int):
        self.iss = Vernier()
        self.ui = ui_static
        self.frozen = [None, None]     # TDC stage-2 level held by FREEZE
        self.counts = {}
        self.stats = {"forced": 0, "rx_words": 0, "rx_partial": 0, "snap_ones": 0, "snap_tail": 0}

    def _settle(self, n=2):
        for _ in range(n):
            self.iss.step({"ui_in": self.ui, "uio_in": 0xFF})

    def tdc_level(self, c: int) -> int:
        if self.frozen[c] is not None:
            return self.frozen[c]
        t = self.iss.tdc[c]["tctrl"]
        if not (t >> 4) & 1:
            return 0
        src = t & 15
        return (self.ui >> src) & 1 if src < 5 else 0

    def _write_reg(self, a: int, v: int):
        if (a & 0xF8) in (0x50, 0x58) and (a & 7) == T_TCTRL:
            c = (a >> 3) & 1
            old = self.iss.tdc[c]["tctrl"]
            if (v >> 7) & 1 and not (old >> 7) & 1:
                self.frozen[c] = self.tdc_level(c)
            elif not (v >> 7) & 1:
                self.frozen[c] = None
        if 0x10 <= a < 0x50 and (a & 15) == L_INSTR_LO:
            self.stats["forced"] += 1
        self.iss.write_reg(a, v)
        self._settle()

    def apply(self, tx: bytes, nbits: int):
        exp = [0] * nbits
        cmp = [True] * nbits
        self.counts[tx[0] if tx else -1] = self.counts.get(tx[0] if tx else -1, 0) + 1
        if nbits < 16:
            return exp, cmp
        cmd, arg = tx[0], tx[1]
        dbits = nbits - 16

        def put(word_i, value, width, compare=True):
            for b in range(width):
                k = 16 + word_i * width + b
                if k < nbits:
                    exp[k] = (value >> (width - 1 - b)) & 1
                    cmp[k] = compare

        if cmd == R.CMD_WRITE_IMEM:
            for i in range(dbits // 24):
                w = int.from_bytes(tx[2 + 3 * i:5 + 3 * i], "big") & 0xFFFFF
                self.iss.write_imem((arg + i) % R.IMEM_DEPTH, w)
                self._settle()
        elif cmd == R.CMD_WRITE_REG:
            for i in range(dbits // 16):
                self._write_reg((arg + i) & 0xFF, int.from_bytes(tx[2 + 2 * i:4 + 2 * i], "big"))
        elif cmd == R.CMD_READ_REG:
            for i in range(-(-dbits // 16)):
                a = (arg + i) & 0xFF
                put(i, self.iss.read_reg(a), 16, compare=(a != R_TB))
        elif cmd == R.CMD_TXF_WRITE:
            for i in range(dbits // 16):
                self.iss.txf_push(arg, int.from_bytes(tx[2 + 2 * i:4 + 2 * i], "big"))
                self._settle()
        elif cmd == R.CMD_RXF_READ:
            for i in range(-(-dbits // 16)):     # popped once its first bit is clocked
                if len(self.iss.lanes[arg & 3].rx):
                    self.stats["rx_words"] += 1
                    self.stats["rx_partial"] += dbits < 16 * (i + 1)
                v = self.iss.rxf_pop(arg)
                self._settle()
                put(i, v, 16)
        elif cmd == R.CMD_TDC_SNAPSHOT:
            lvl = self.tdc_level(arg & 1)
            self.stats["snap_ones"] += lvl
            self.stats["snap_tail"] += lvl and dbits > 8 * R.SNAPSHOT_BYTES
            for i in range(-(-dbits // 8)):
                put(i, (0xFF * lvl) if i < R.SNAPSHOT_BYTES else 0, 8)
        return exp, cmp


# ---------------------------------------------------------------------------
class Fuzzer:
    def __init__(self, rng: random.Random, ref: Reference, wordgen: T.WordGen):
        self.rng = rng
        self.ref = ref
        self.g = wordgen
        self.pending: list = []   # queued transactions of a multi-transaction sequence

    def _reg_value(self, a: int, burst: dict) -> int:
        """Random value for register `a`, constrained where the reference needs it."""
        rng, iss = self.rng, self.ref.iss
        v = rng.getrandbits(16)
        if a == R_CTRL:
            return v & 0xFFF0 if rng.random() < 0.15 else v & 0x3000   # EN always 0
        if a == R_RO:
            return v & ~1        # ring oscillator off: it makes the event-driven sim ~100x slower
        if (a & 0xF8) in (0x50, 0x58) and (a & 7) == T_TCTRL:
            old = iss.tdc[(a >> 3) & 1]["tctrl"]
            v &= 0x07FF
            if (v ^ old) & 0x80:                 # FREEZE changes: keep EN and SRC
                v = (v & ~0x1F) | (old & 0x1F)
            elif (old >> 4) & 1:                 # EN was 1: keep SRC (EN may fall)
                v = (v & ~0x0F) | (old & 0x0F)
            elif (v >> 4) & 1:                   # EN rises: static source only
                v = (v & ~0x0F) | rng.choice(TDC_STATIC_SRC)
            return v
        if 0x10 <= a < 0x50 and (a & 15) == L_INSTR_LO:
            w = safe_forced(rng)
            hi = a - 1
            if hi in burst:                      # INSTR_HI written in the same burst
                burst[hi] = (w >> 16) & 15
            else:                                # keep the held INSTR_HI: pick a matching op
                held = iss.read_reg(hi)
                for _ in range(200):
                    if (w >> 16) == held:
                        break
                    w = safe_forced(rng)
                if (w >> 16) != held:
                    return None                  # no safe instruction with this op: skip
            return w & 0xFFFF
        return v

    def _addr(self) -> int:
        rng = self.rng
        r = rng.random()
        if r < 0.25:
            return rng.randrange(0x0A)
        if r < 0.65:
            return 0x10 + 0x10 * rng.randrange(4) + rng.randrange(16)
        if r < 0.8:
            return 0x50 + rng.randrange(16)
        return rng.randrange(256)

    def transaction(self) -> bytes:
        rng = self.rng
        kind = rng.choices(["imem", "wreg", "rreg", "txf", "rxf", "snap", "unknown", "fill", "tdc"],
                           weights=[12, 24, 18, 10, 12, 8, 5, 10, 5])[0]
        iss = self.ref.iss
        if self.pending:
            return self.pending.pop(0)
        if kind == "fill":
            # TX FIFO -> RX FIFO round trip with forced PULL, MOV ISR OSR, PUSH on one
            # lane (three transactions), or a single PUSH: TXF data becomes visible
            # through RXF_READ, and the RX FIFOs hold data for RXF_READ aborts
            lane = rng.randrange(4)
            seq = [isa.push(block=False)]
            if rng.random() < 0.6:
                seq = [isa.pull(block=False), isa.mov("isr", "osr"), isa.push(block=False)]
            txs = []
            for w in seq:
                w |= rng.randrange(32) << 11
                txs.append(bytes([R.CMD_WRITE_REG, 0x10 + 0x10 * lane + 8]) + bytes(
                    [0, (w >> 16) & 15, (w >> 8) & 0xFF, w & 0xFF]))
            self.pending = txs[1:]
            return txs[0]
        if kind == "tdc":
            # enable a channel on a static source, preferably one at level 1
            c = rng.randrange(2)
            old = iss.tdc[c]["tctrl"]
            if (old >> 4) & 1 or (old >> 7) & 1:
                v = old & ~0x90                       # disable (EN and FREEZE both 0 -> no edge)
                v = old & ~0x10 if (old >> 7) & 1 else v
            else:
                ones = [b for b in range(5) if (self.ref.ui >> b) & 1]
                src = rng.choice(ones) if ones and rng.random() < 0.8 else rng.choice(TDC_STATIC_SRC)
                v = (old & ~0x1F) | 0x10 | src
            return bytes([R.CMD_WRITE_REG, 0x50 + 8 * c]) + v.to_bytes(2, "big")
        if kind == "imem":
            a = rng.randrange(256)
            n = rng.randint(1, 5)
            data = b""
            for i in range(n):
                w = self.g.word((a + i) % R.IMEM_DEPTH)
                data += ((rng.randrange(16) << 20) | w).to_bytes(3, "big")
            return bytes([R.CMD_WRITE_IMEM, a]) + data
        if kind == "wreg":
            a = self._addr()
            n = rng.randint(1, 6)
            burst = {}
            for i in range(n):
                burst[(a + i) & 0xFF] = None
            for i in range(n):
                ai = (a + i) & 0xFF
                if burst[ai] is None:
                    burst[ai] = self._reg_value(ai, burst)
            vals = []
            for i in range(n):
                v = burst[(a + i) & 0xFF]
                if v is None:
                    break
                vals.append(v)
            if not vals:
                vals = [0]
                a = 0xFF
            return bytes([R.CMD_WRITE_REG, a]) + b"".join(v.to_bytes(2, "big") for v in vals)
        if kind == "rreg":
            return bytes([R.CMD_READ_REG, self._addr()]) + bytes(2 * rng.randint(1, 8))
        if kind == "txf":
            n = rng.randint(1, 6)
            return bytes([R.CMD_TXF_WRITE, rng.randrange(4)]) + bytes(
                rng.getrandbits(8) for _ in range(2 * n))
        if kind == "rxf":
            return bytes([R.CMD_RXF_READ, rng.randrange(4)]) + bytes(2 * rng.randint(1, 6))
        if kind == "snap":
            nb = rng.randint(46, 52) if rng.random() < 0.7 else rng.randint(1, 45)
            on = [c for c in range(2) if self.ref.tdc_level(c)]
            c = rng.choice(on) if on and rng.random() < 0.7 else rng.randrange(2)
            return bytes([R.CMD_TDC_SNAPSHOT, c]) + bytes(nb)
        cmd = rng.choice([c for c in range(256) if c not in KNOWN_CMDS])
        return bytes([cmd]) + bytes(rng.getrandbits(8) for _ in range(rng.randint(1, 10)))


def _bits(tx: bytes):
    return [(b >> (7 - i)) & 1 for b in tx for i in range(8)]


@cocotb.test()
async def test_host_fuzz(dut):
    seed = int(os.environ.get("HOST_FUZZ_SEED", "0xF022"), 0)
    n = int(os.environ.get("HOST_FUZZ_N", 250))
    rng = random.Random(seed)
    dut._log.info(f"host fuzz: HOST_FUZZ_SEED={seed:#x} HOST_FUZZ_N={n}")
    d, t, chk = await setup(dut)
    ui_static = rng.randint(1, 30)      # ui_in[4:0]: at least one 0 and one 1
    cur = LogicArray(dut.ui_in.value)   # CocotbTransport read-modify-writes only bits 7:5
    for b in range(5):
        cur[b] = (ui_static >> b) & 1
    dut.ui_in.value = cur
    await ClockCycles(dut.clk, 2)
    ref = Reference(ui_static)
    g = T.WordGen(rng)
    fz = Fuzzer(rng, ref, g)

    # known IMEM contents (trace words) so the final execution check is defined
    words = g.words(0, R.IMEM_DEPTH)
    await d.write_imem(0, words)
    for a, w in enumerate(words):
        ref.iss.write_imem(a, w)
    ref._settle()

    stats = {"aborted": 0, "bits": 0}
    for i in range(n):
        tx = fz.transaction()
        nb = len(tx) * 8
        if rng.random() < P_ABORT:
            nb = rng.randrange(nb)
            stats["aborted"] += 1
        half = rng.choice([5 * CLK_NS, 5 * CLK_NS, rng.randint(5 * CLK_NS, 40 * CLK_NS)])
        t.set_timing(half, cs_setup_ns=rng.randint(3 * CLK_NS, 2 * half),
                     cs_hold_ns=rng.randint(3 * CLK_NS, 2 * half),
                     cs_high_ns=rng.randint(3 * CLK_NS, 2 * half))
        await Timer(rng.randint(1, 2 * CLK_NS - 1), unit="ns")     # random phase vs clk
        exp, cmpm = ref.apply(tx, nb)
        got = await t.xfer_bits(_bits(tx)[:nb])
        stats["bits"] += nb
        bad = [k for k in range(nb) if cmpm[k] and got[k] != exp[k]]
        assert not bad, (
            f"transaction {i} (HOST_FUZZ_SEED={seed:#x}): tx={tx.hex()} cut at {nb}/{len(tx) * 8} "
            f"bits, SCK half {half} ns: MISO bit(s) {bad[:8]} differ\n"
            f"  expected {''.join(map(str, exp))}\n  got      {''.join(map(str, got))}")

    # ---- end state
    await ClockCycles(dut.clk, 10)
    got = await d.read_reg(0x00, 256)
    diffs = []
    for a in range(256):
        e = ref.iss.read_reg(a)
        if a != R_TB and got[a] != e:
            mr = R.REG_MAP.get(a)
            diffs.append(f"0x{a:02X} {mr.name if mr else 'unmapped'}: got {got[a]:#06x} expected {e:#06x}")
    assert not diffs, "register mismatches after fuzz:\n  " + "\n  ".join(diffs)
    for lane in range(R.NLANES):
        k = len(ref.iss.lanes[lane].rx)
        tx = bytes([R.CMD_RXF_READ, lane]) + bytes(2 * (k + 1))
        exp, _ = ref.apply(tx, 8 * len(tx))
        rx = await t.xfer_bits(_bits(tx))
        assert rx == exp, f"lane {lane} RX FIFO drain ({k} words + 1 empty read) differs"
    flags = await d.read1(R.FLAGS)
    assert flags == ref.iss.read_reg(R.FLAGS), f"FLAGS {flags:#06x} != {ref.iss.read_reg(R.FLAGS):#06x}"
    await T.run(dut, d, dict(enumerate(ref.iss.imem)), what="IMEM after fuzz")
    chk.check()
    names = {R.CMD_WRITE_IMEM: "WRITE_IMEM", R.CMD_WRITE_REG: "WRITE_REG", R.CMD_READ_REG: "READ_REG",
             R.CMD_TXF_WRITE: "TXF_WRITE", R.CMD_RXF_READ: "RXF_READ", R.CMD_TDC_SNAPSHOT: "TDC_SNAPSHOT"}
    mix = {}
    for c, k in ref.counts.items():
        nm = names.get(c, "unknown")
        mix[nm] = mix.get(nm, 0) + k
    halted = [ln.n for ln in ref.iss.lanes if ln.halted]
    dut._log.info(f"host fuzz ok: {n} transactions ({stats['aborted']} aborted), {stats['bits']} bits, "
                  f"mix {mix}, final FLAGS {flags:#06x}, halted lanes {halted}, reference {ref.stats}")
