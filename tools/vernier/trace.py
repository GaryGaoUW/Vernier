"""Execution-based IMEM checks (simulation only).

IMEM cannot be read back since spec v1.5 (READ_IMEM removed). These helpers
check IMEM contents by running them: lane 0 executes one instruction per clk
(CLKDIV = 1.0) and every instruction leaves a visible, per-word trace on the
pins, which the testbench samples every clk:

    side-set [15:11]  -> uo_out[4:0]      (SIDE_BASE 0, SIDE_COUNT 5, no enable bit)
    SET PINS imm      -> uio_out[4:0]     (SET_BASE 8, SET_COUNT 5)
    SET PINDIRS imm   -> uio_oe[4:0]
    MOV PINS, op X    -> uio_out[7:0]     (OUT_BASE 8, OUT_COUNT 8; X preset to 3)
    JMP addr          -> program flow (and side-set)
    ALU X += imm      -> seen by the following MOV words (op 8: the only op
                         with bit 19 set)

Word kinds and the bits they exercise (spec 4.5, 5.1, 5.6, 5.8):

    "setp"  op 7, dst 0, imm      "setd"  op 7, dst 4, imm
    "mov"   op 5, dst 0, op 0/1/2, src X   (bits [7:6])
    "jmp"   op 0, cond 0, addr    "addx"  op 8, fn 2, imm

Only bit 5 of a word is used by no instruction, so it cannot be observed.

The expected pin trace is computed from the IMEM model (a dict addr -> word)
by a tiny simulator of these five kinds; any other word raises ValueError.
"""

from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from . import regs as R

KINDS = ("setp", "setd", "mov", "jmp", "addx")
X_PRESET = 3


def mov_low8(op: int, x: int) -> int:
    """Low 8 bits of MOV op(X): 0 none, 1 invert, 2 bit-reverse (spec 5.6)."""
    v = {0: x, 1: ~x, 2: int(f"{x & 0xFFFF:016b}"[::-1], 2)}[op]
    return v & 0xFF

TRACE_LANE = 0
# PINCTRL0: OUT_BASE 8, OUT_COUNT 8, SET_BASE 8, SET_COUNT 5
TRACE_PINCTRL0 = 8 | (8 << 4) | (8 << 9) | (5 << 13)
# PINCTRL1: IN_BASE 0, SIDE_BASE 0, SIDE_COUNT 5
TRACE_PINCTRL1 = 5 << 8


def _enc(op: int, args: int, side: int) -> int:
    assert 0 <= op < 16 and 0 <= args < (1 << 11) and 0 <= side < 32
    return (op << 16) | (side << 11) | args


def encode(kind: str, side: int, val: int) -> int:
    """20-bit word of the given kind. ``val``: imm (setp/setd/addx), MOV op
    0..2 (mov), target address (jmp)."""
    if kind == "setp":
        return _enc(7, (0 << 8) | (val & 0x1F), side)
    if kind == "setd":
        return _enc(7, (4 << 8) | (val & 0x1F), side)
    if kind == "mov":
        assert val in (0, 1, 2)
        return _enc(5, (0 << 8) | (val << 6) | 1, side)
    if kind == "jmp":
        return _enc(0, val % R.IMEM_DEPTH, side)
    if kind == "addx":
        return _enc(8, (2 << 8) | (val & 0x1F), side)
    raise ValueError(kind)


def decode(w: int) -> Tuple[str, int, int]:
    """Inverse of :func:`encode`; raises ValueError for any other word."""
    op, side, a = (w >> 16) & 0xF, (w >> 11) & 0x1F, w & 0x7FF
    if w >> 20:
        raise ValueError(f"{w:#x}: more than 20 bits")
    if op == 7 and a & 0xE0 == 0 and (a >> 8) in (0, 4):
        return ("setp" if a >> 8 == 0 else "setd"), side, a & 0x1F
    if op == 5 and a & 0x73F == 1 and (a >> 6) & 3 != 3:
        return "mov", side, (a >> 6) & 3
    if op == 0 and a & 0x7E0 == 0:
        return "jmp", side, a & 0x1F
    if op == 8 and a & 0x7E0 == 2 << 8:
        return "addx", side, a & 0x1F
    raise ValueError(f"{w:#07x} is not a trace word")


def obs_key(w: int, addr: int) -> tuple:
    """What a word looks like on the pins (two words with the same key at
    different addresses could be swapped unnoticed)."""
    kind, side, val = decode(w)
    if kind in ("setp", "setd", "mov"):
        return kind, side, val
    if kind == "jmp" and val == (addr + 1) % R.IMEM_DEPTH:
        return "side", side
    if kind == "addx":
        return "side", side
    return kind, side, val


class WordGen:
    """Random trace words with pairwise distinct pin signatures."""

    def __init__(self, rng: random.Random, weights=(35, 35, 16, 7, 7)):
        self.rng = rng
        self.weights = weights
        self.used = set()

    def word(self, addr: int) -> int:
        """A word for ``addr`` (a "jmp" targets addr + 1, so flow stays linear)."""
        for _ in range(10000):
            kind = self.rng.choices(KINDS, self.weights)[0]
            side = self.rng.getrandbits(5)
            val = {"mov": self.rng.randrange(3), "jmp": addr + 1}.get(kind, self.rng.getrandbits(5))
            w = encode(kind, side, val)
            k = obs_key(w, addr)
            if k not in self.used:
                self.used.add(k)
                return w
        raise RuntimeError("out of distinct trace words")

    def words(self, start: int, n: int) -> List[int]:
        return [self.word((start + i) % R.IMEM_DEPTH) for i in range(n)]


def complement(w: int) -> int:
    """Same kind of slot with every observable bit flipped: side ^ 0x1F,
    setp <-> setd with imm ^ 0x1F, MOV op + 1 (mod 3), addx imm ^ 0x1F;
    a jmp keeps its target."""
    kind, side, val = decode(w)
    side ^= 0x1F
    if kind == "setp":
        return encode("setd", side, val ^ 0x1F)
    if kind == "setd":
        return encode("setp", side, val ^ 0x1F)
    if kind == "mov":
        return encode("mov", side, (val + 1) % 3)
    if kind == "addx":
        return encode("addx", side, val ^ 0x1F)
    return encode("jmp", side, val)


# (value, mask) for each of the three sampled ports
Obs = Tuple[int, int, int]
Exp = Tuple[Tuple[int, int], Tuple[int, int], Tuple[int, int]]


@dataclass
class Step:
    pc: int
    word: int
    exp: Exp


def expect(imem: Dict[int, int], start: int, steps: int) -> List[Step]:
    """Pin state after each of ``steps`` instructions from PC = ``start``
    (WRAP_TOP 31 / WRAP_BOTTOM 0, i.e. plain mod-32 increment), X = X_PRESET
    at the start. Bits not yet written by the program are masked out."""
    out_v = out_m = oe_v = oe_m = 0
    x = X_PRESET
    pc = start % R.IMEM_DEPTH
    res = []
    for _ in range(steps):
        if pc not in imem:
            raise ValueError(f"trace reaches IMEM[{pc}], which is not in the model")
        w = imem[pc]
        kind, side, val = decode(w)
        nxt = (pc + 1) % R.IMEM_DEPTH
        if kind == "setp":
            out_v = (out_v & ~0x1F) | val
            out_m |= 0x1F
        elif kind == "setd":
            oe_v = (oe_v & ~0x1F) | val
            oe_m |= 0x1F
        elif kind == "mov":
            out_v = mov_low8(val, x)
            out_m = 0xFF
        elif kind == "addx":
            x = (x + val) & 0xFFFF
        elif kind == "jmp":
            nxt = val
        res.append(Step(pc, w, ((side, 0x1F), (out_v, out_m), (oe_v, oe_m))))
        pc = nxt
    return res


def _match(o: Obs, e: Exp) -> bool:
    return all((ov & m) == (ev & m) for ov, (ev, m) in zip(o, e))


def find(samples: Sequence[Obs], exp: Sequence[Step]) -> Tuple[bool, str]:
    """Look for ``exp`` as consecutive samples. Returns (found, diagnostic)."""
    best_k, best_n = 0, -1
    for k in range(len(samples) - len(exp) + 1):
        n = 0
        while n < len(exp) and _match(samples[k + n], exp[n].exp):
            n += 1
        if n == len(exp):
            return True, ""
        if n > best_n:
            best_k, best_n = k, n
    if best_n < 0:
        return False, f"only {len(samples)} samples for {len(exp)} steps"
    i = best_n
    s, e = samples[best_k + i], exp[i]
    return False, (
        f"longest match: {i} of {len(exp)} steps (from sample {best_k}); step {i} "
        f"PC={e.pc} word={e.word:#07x} {decode(e.word)}: pins "
        f"uo[4:0]={s[0]:#04x} uio_out={s[1]:#04x} uio_oe[4:0]={s[2]:#04x}, expected "
        + " ".join(f"{n}={v:#04x}/m{m:#04x}" for n, (v, m) in zip(("uo", "uio_out", "uio_oe"), e.exp)))


# ---------------------------------------------------------------------------
# cocotb part
# ---------------------------------------------------------------------------
def _sample(dut) -> Obs:
    return (dut.uo_out.value.to_unsigned() & 0x1F, dut.uio_out.value.to_unsigned() & 0xFF,
            dut.uio_oe.value.to_unsigned() & 0x1F)


async def run(dut, d, imem: Dict[int, int], start: int = 0, steps: Optional[int] = None,
              what: str = "IMEM") -> None:
    """Run lane 0 from ``start`` and assert the pins follow ``imem``
    (default: ``steps`` = IMEM_DEPTH + 8, so a full loop plus the wrap).
    Uses lane 0 config, OWNER_LO/HI, CTRL; leaves all lanes disabled."""
    import cocotb
    from cocotb.triggers import ClockCycles, FallingEdge

    if steps is None:
        steps = R.IMEM_DEPTH + 8
    exp = expect(imem, start, steps)          # raises early if the model is incomplete
    lane_base = R.lane_addr(TRACE_LANE, "CLKDIV_INT")
    halt_bit = 1 << (R.FLAGS_HALT_SHIFT + TRACE_LANE)
    await d.write_reg(R.CTRL, 0)
    await d.write_reg(R.FLAGS, halt_bit)      # W1C: start with HALT[0] clear
    await d.write_reg(R.OWNER_LO, [0, 0])     # lane 0 owns every pin
    await d.write_reg(lane_base, [1, 0, 0x001F, 0, TRACE_PINCTRL0, TRACE_PINCTRL1, start])
    # X <- 3 for the MOV words (forced instruction, spec 5.9; runs with EN = 0)
    await d.write_reg(R.lane_addr(TRACE_LANE, "INSTR_HI"), [7, (1 << 8) | X_PRESET])
    await d.write_reg(R.CTRL, 1 << (R.CTRL_RESTART_SHIFT + TRACE_LANE))

    samples: List[Obs] = []

    async def sampler():
        while True:
            await FallingEdge(dut.clk)
            samples.append(_sample(dut))

    task = cocotb.start_soon(sampler())
    await d.write_reg(R.CTRL, 1 << TRACE_LANE)
    await ClockCycles(dut.clk, steps + 16)
    task.cancel()
    await d.write_reg(R.CTRL, 0)
    flags = await d.read1(R.FLAGS)
    assert flags & halt_bit == 0, f"{what}: lane 0 hit an illegal instruction (FLAGS {flags:#06x})"
    ok, why = find(samples, exp)
    assert ok, f"{what}: pin trace does not follow the IMEM model: {why}"
