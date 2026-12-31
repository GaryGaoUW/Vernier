"""Test programs shared by the ISS smoke tests and the cocotb DUT lockstep test.

A `Program` is pure data: IMEM image, lane configs, TX preload, global register
writes, optional host writes during the run. Expected behaviour always comes from the
ISS; these programs only aim to exercise each instruction class.
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field

from . import isa
from .config import LaneCfg, ctrl
from .model import (IMEM_DEPTH, L_INSTR_HI, R_CTRL, R_EVT, R_FDLY, R_OWNER_HI, R_OWNER_LO,
                    Vernier, lane_base)


@dataclass
class Program:
    name: str
    imem: dict = field(default_factory=dict)          # addr -> word
    lanes: dict = field(default_factory=dict)         # lane -> LaneCfg
    tx: dict = field(default_factory=dict)            # lane -> [words] (<= 4)
    globals_: dict = field(default_factory=dict)      # addr -> value (before enable)
    en_mask: int | None = None
    cycles: int = 400
    # host writes while lanes run: (cycle after enable commit, start addr, [values])
    host_writes: list = field(default_factory=list)
    input_seed: int = 1
    input_activity: float = 0.1   # per-bit flip probability per cycle, ui_in[4:0], [6]
    ext_activity: float = 0.03    # per-bit flip probability of external uio pull-low
    seed_info: str = ""

    @property
    def mask(self) -> int:
        if self.en_mask is not None:
            return self.en_mask
        m = 0
        for n in self.lanes:
            m |= 1 << n
        return m

    def image(self) -> list[int]:
        img = [0] * IMEM_DEPTH
        for a, w in self.imem.items():
            img[a] = w
        return img

    def place(self, lane: int, origin: int, lines, cfg: LaneCfg | None = None, wrap=True):
        """Assemble `lines` at `origin` for `lane`; START/WRAP default to the block."""
        cfg = cfg or LaneCfg()
        words = isa.assemble(lines, cfg.side_count, cfg.side_en)
        for i, w in enumerate(words):
            self.imem[origin + i] = w
        cfg.start = cfg.start or origin
        if wrap:
            cfg.wrap_bottom = cfg.wrap_bottom or origin
            if cfg.wrap_top == LaneCfg.wrap_top:  # still the reset value
                cfg.wrap_top = origin + len(words) - 1
        self.lanes[lane] = cfg
        return self

    def enable_value(self) -> int:
        m = self.mask
        return ctrl(en=m, restart=m | 0xF, tb_rst=True, div_rst=True)

    def listing(self) -> str:
        out = []
        for n, cfg in sorted(self.lanes.items()):
            out.append(f"; lane {n}: {cfg}")
        img = self.image()
        for a in range(IMEM_DEPTH):
            if a in self.imem:
                # disassemble with the config of the lane whose block contains it
                cfg = next((c for c in self.lanes.values()
                            if min(c.wrap_bottom & 31, c.start) <= a
                            <= max(c.wrap_top & 31, c.start)),
                           LaneCfg())
                out.append(f"{a:2d}: {img[a]:05x}  {isa.disasm(img[a], cfg.side_count, cfg.side_en)}")
        return "\n".join(out)


def load_into_iss(v: Vernier, p: Program):
    """Zero-latency load for ISS-only runs (same register write order as the DUT test)."""
    for a, w in enumerate(p.image()):
        v.write_imem(a, w)
    for n, cfg in p.lanes.items():
        for a, val in cfg.regs(n).items():
            v.write_reg(a, val)
    for a, val in p.globals_.items():
        v.write_reg(a, val)
    for n, words in p.tx.items():
        for w in words:
            v.txf_push(n, w)
    v.step()
    v.write_reg(R_CTRL, p.enable_value())
    v.step()


# ----------------------------------------------------------------------------- directed

def p_jmp() -> Program:
    p = Program("jmp", cycles=400)
    p.place(0, 0, [
        "set x, 5",
        "set pins, 1",
        "jmp x--, 1",
        "set y, 3",
        "set pins, 2",
        "jmp y--, 4",
        "jmp !x, 0",
        "jmp !y, 9",
        "set pins, 3",
        "jmp x!=y, 11",
        "set pins, 0",
        "jmp pin, 13",
        "jmp 11",
        "jmp !osre, 15",
    ], LaneCfg(set_count=2, jmp_pin=1))
    p.imem[14] = isa.asm("pull noblock")
    p.imem[15] = isa.asm("jmp 3")
    p.lanes[0].wrap_top = 15
    p.place(1, 16, [
        "set x, 2", "set y, 2", "jmp x!=y, 16", "add y, 1", "jmp x!=y, 21",
        "set pins, 1", "set pins, 0", "jmp !osre, 16", "pull block", "jmp !osre, 16",
    ], LaneCfg(set_base=2, set_count=1))
    p.tx[1] = [0x1111, 0x2222, 0x3333, 0x4444]
    return p


def p_wait() -> Program:
    p = Program("wait", cycles=600, input_activity=0.05)
    p.place(0, 0, [
        "wait 1 gpio 0", "set pins, 1", "wait 0 gpio 0", "set pins, 0",
        "wait 1 pin 2", "set pins, 1", "wait 0 pin 9", "set pins, 0",
    ], LaneCfg(set_count=1, in_base=1))
    p.place(1, 8, [
        "mov x, tb", "add x, 31", "wait 1 time 0", "set pins, 1", "add x, 20",
        "wait 0 time 0", "set pins, 0", "wait 0 tdc 0", "wait 0 tdc 1",
    ], LaneCfg(set_base=1, set_count=1))
    p.place(2, 17, [
        "evt set 3", "set pins, 1 [7]", "wait 0 evt 3", "set pins, 0",
    ], LaneCfg(set_base=2, set_count=1))
    p.place(3, 21, [
        "wait 1 evt 3", "set pins, 1 [3]", "set pins, 0 [3]",
    ], LaneCfg(set_base=3, set_count=1, clkdiv_int=2))
    return p


def p_in() -> Program:
    p = Program("in", cycles=500)
    p.place(0, 0, [
        "set x, 21", "set y, 10", "in x, 5", "in y, 3", "in null, 2", "in tb, 4",
        "in isr, 2", "in osr, 16", "mov x, isr", "in pins, 16", "mov y, isr",
        "push block", "in x, 1", "push iffull noblock", "jmp 2",
    ], LaneCfg(in_base=3))
    p.place(1, 16, [
        "set x, 13", "in x, 4", "in pins, 3", "mov pins, isr",
    ], LaneCfg(in_shr=True, autopush=True, push_thr=12, out_count=16))
    p.place(2, 20, ["in tb, 5 [3]", "mov pins, isr"],
            LaneCfg(autopush=True, push_thr=20, out_base=8, out_count=8))
    p.globals_[R_OWNER_HI] = 0xAAAA  # P8..P15 owned by lane 2
    p.place(3, 22, ["set pindirs, 31", "in pins, 1"], LaneCfg(set_base=8, set_count=5))
    return p


def p_out() -> Program:
    p = Program("out", cycles=500)
    p.place(0, 0, [
        "out pins, 3", "out x, 5", "out y, 2", "out null, 1", "out pindirs, 4",
        "out isr, 4", "mov pins, isr", "out fdly, 9", "jmp 0",
    ], LaneCfg(autopull=True, pull_thr=16, out_base=12, out_count=7))
    p.tx[0] = [0xA5C3, 0x0F0F, 0x1234, 0xFFFF]
    p.place(1, 16, [
        "pull block", "out pins, 4", "out pc, 6", "jmp 16",
    ], LaneCfg(out_shr=True, out_base=2, out_count=4))
    # out pc, 6: 0x0154 -> PC 21; 0x0370 -> d = 0x37, only d[4:0] is used -> PC 23 (v1.5);
    # 0x0123 -> PC 18 (out pc again, d = 0) -> PC 0
    p.tx[1] = [0x0154, 0x0370, 0x0123, 0x0000]
    p.imem[21] = isa.asm("out pins, 4")
    p.imem[22] = isa.asm("jmp 16")
    p.imem[23] = isa.asm("jmp 16")
    p.imem[18] = isa.asm("out pc, 6")
    p.place(2, 24, ["out x, 4", "out y, 4"], LaneCfg(autopull=True, pull_thr=8, out_shr=True))
    p.tx[2] = [0x4321, 0x8765]
    p.globals_[R_OWNER_LO] = 0x0050  # P2, P3 -> lane 1
    p.globals_[R_OWNER_HI] = 0x0000
    return p


def p_pushpull() -> Program:
    p = Program("pushpull", cycles=500)
    p.place(0, 0, [
        "set x, 7", "in x, 16", "push block", "push noblock", "in x, 3",
        "push iffull block", "push block", "push noblock", "push block", "set pins, 1",
    ], LaneCfg(push_thr=3, set_count=1))
    p.place(1, 16, [
        "pull ifempty block", "mov x, osr", "pull ifempty noblock", "pull noblock",
        "mov y, osr", "pull block", "set pins, 1", "pull noblock", "mov x, osr",
    ], LaneCfg(pull_thr=4, set_base=1, set_count=1))
    p.tx[1] = [0x0101, 0x0202]
    p.place(2, 25, ["set x, 3", "in x, 2", "push block side 1", "set pins, 0 side 0"],
            LaneCfg(side_count=1, side_base=2, set_base=3, set_count=1))
    return p


def p_mov() -> Program:
    p = Program("mov", cycles=400)
    p.place(0, 0, [
        "mov x, pins", "mov y, ~x", "mov isr, ::y", "mov osr, status", "mov pins, ~osr",
        "mov x, tb", "mov y, tdcc0", "mov x, tdcf0", "mov y, tdcc1", "mov x, tdcf1",
        "mov y, evts", "mov fdly, ~y", "mov isr, x", "mov osr, isr", "mov x, null",
        "mov pc, x",
    ], LaneCfg(in_base=2, out_base=0, out_count=5))
    p.globals_[R_EVT] = 0x5A
    p.tx[0] = [1]
    p.place(1, 16, ["mov pins, ~null", "mov pins, null", "mov pins, ::pins"],
            LaneCfg(out_base=8, out_count=16))
    p.globals_[R_OWNER_HI] = 0x5555
    return p


def p_evt() -> Program:
    p = Program("evt", cycles=800)
    p.place(0, 0, ["set pins, 1", "evt set 0 wait", "set pins, 0", "evt set 1 wait"],
            LaneCfg(set_count=1, clkdiv_int=3))
    p.place(1, 8, ["wait 1 evt 0", "set pins, 1 [2]", "set pins, 0", "wait 1 evt 1"],
            LaneCfg(set_base=1, set_count=1))
    p.place(2, 16, ["evt set 5", "evt clr 5", "evt set 6", "mov x, evts", "evt clr 6 [4]"],
            LaneCfg())
    p.place(3, 24, ["evt clr 5", "evt set 5", "wait 0 evt 5", "set pins, 1", "set pins, 0"],
            LaneCfg(set_base=3, set_count=1))
    return p


def p_set_alu() -> Program:
    p = Program("set_alu", cycles=300)
    p.place(0, 0, [
        "set x, 31", "set y, 17", "add x, y", "sub x, y", "sub x, y", "sub x, y",
        "add x, 31", "sub x, 7", "add y, 30", "sub y, 29", "set pins, 21", "set pindirs, 10",
        "set pins, 10",
    ], LaneCfg(set_base=6, set_count=5))
    p.globals_[R_OWNER_HI] = 0
    return p


def p_sideset() -> Program:
    p = Program("sideset_delay", cycles=500, input_activity=0.02)
    p.place(0, 0, [
        "set x, 3 side 1 [3]", "set pins, 3 side 2", "mov y, y", "wait 1 gpio 4 side 3 [1]",
        "out pins, 2 side 0", "jmp x--, 1 side 1 [2]",
    ], LaneCfg(side_count=2, side_base=0, set_base=0, set_count=2, out_base=1,
               out_count=2, autopull=True))
    p.tx[0] = [0xFFFF, 0x0000, 0xAAAA, 0x5555]
    p.place(1, 16, ["set x, 1 side 3 [1]", "set x, 2 [3]", "set x, 3 side 0"],
            LaneCfg(side_count=3, side_en=True, side_base=3))
    p.place(2, 24, ["set pins, 1 side 1 [7]", "set pins, 0 side 0 [7]"],
            LaneCfg(side_count=1, side_base=9, side_pindir=True, set_base=9, set_count=1))
    p.globals_[R_OWNER_LO] = 0x0000 | (1 << 6) | (1 << 8) | (1 << 10)  # P3..P5 lane 1
    p.globals_[R_OWNER_HI] = 0x0008  # P9 -> lane 2
    return p


def p_divider() -> Program:
    p = Program("divider", cycles=700)
    for n, (i, f) in enumerate([(1, 0), (1, 128), (2, 64), (3, 255)]):
        p.place(n, 8 * n, ["set pins, 1", "set pins, 0 [1]"],
                LaneCfg(clkdiv_int=i, clkdiv_frac=f, set_base=n, set_count=1))
    p.globals_[R_OWNER_LO] = 0b11100100  # P0..P3 -> lanes 0..3
    return p


def p_wrap() -> Program:
    p = Program("wrap", cycles=300)
    p.place(0, 0, ["set pins, 1", "set pins, 0", "add x, 1", "set pins, 2", "jmp !x, 0"],
            LaneCfg(set_count=2, wrap_bottom=2, wrap_top=3))
    p.lanes[0].wrap_bottom = 2
    p.place(1, 28, ["add x, 1", "add y, 1", "set pins, 1", "set pins, 0"],
            LaneCfg(set_base=4, set_count=1, wrap_bottom=5, wrap_top=10))
    p.lanes[1].wrap_bottom, p.lanes[1].wrap_top = 5, 10  # never reached: PC 31 -> 0
    p.place(2, 16, ["jmp 17", "jmp 18", "add y, 2", "jmp 16"], LaneCfg(), wrap=False)
    # v1.5: WRAP fields are 6 bits in EXECCTRL (read back raw), only bits [4:0] are used:
    # raw 53/54 act as 21/22, so "jmp 20" at 23 is never reached.
    p.place(3, 20, ["add x, 1", "add y, 2", "add x, 3", "jmp 20"],
            LaneCfg(wrap_bottom=32 + 21, wrap_top=32 + 22))
    p.globals_[R_OWNER_LO] = 0x0100  # P4 -> lane 1
    return p


def p_illegal() -> Program:
    p = Program("illegal", cycles=200)
    p.place(0, 0, ["set pins, 1", "set x, 3", ".word 0x90000", "set pins, 0"],
            LaneCfg(set_count=1))
    p.place(1, 8, ["set x, 1", ".word 0x20500"], LaneCfg())
    p.place(2, 16, ["mov x, ~null", ".word 0x500C1"], LaneCfg())
    p.place(3, 24, ["add y, 3", ".word 0x10300"], LaneCfg())
    return p


def p_forced() -> Program:
    p = Program("forced", cycles=2500, en_mask=0b0011)
    p.place(0, 0, ["add x, 1", "set pins, 1", "set pins, 0 [5]"], LaneCfg(set_count=1))
    p.place(1, 8, ["set y, 1", "pull block"], LaneCfg(side_count=1, side_base=2))
    p.place(2, 24, ["set x, 9"], LaneCfg())
    b0, b1, b2 = lane_base(0), lane_base(1), lane_base(2)

    def hw(word):
        return [(word >> 16) & 15, word & 0xFFFF]

    p.host_writes = [
        (20, b0 + L_INSTR_HI, hw(isa.asm("add y, 5"))),
        (700, b2 + L_INSTR_HI, hw(isa.asm("set y, 7"))),          # lane 2 disabled
        # jmp 29 with reserved addr bit 5 set: hardware ignores it -> PC 29 (v1.5)
        (1200, b2 + L_INSTR_HI, hw(isa.asm("jmp 29") | 0x20)),
        (1700, b1 + L_INSTR_HI, hw(isa.asm("pull block side 1", 1))),  # stalls: discard
        (2100, b0 + L_INSTR_HI, hw(0xA0000)),                     # illegal -> halt
    ]
    return p


def p_owner() -> Program:
    p = Program("owner_mux", cycles=400)
    for n in range(4):
        p.place(n, 8 * n, [f"set x, {n + 1}", "mov pins, x", "mov pins, ~x", "out pindirs, 16"],
                LaneCfg(out_base=0, out_count=16, out_shr=bool(n & 1), autopull=True))
        p.tx[n] = [0x1234 * (n + 1) & 0xFFFF, 0xF0F0 >> n]
    p.globals_[R_OWNER_LO] = 0xE4E4
    p.globals_[R_OWNER_HI] = 0x1B6C
    p.host_writes = [(150, R_OWNER_LO, [0x4E4E, 0xC6B1])]
    return p


def p_evt_host() -> Program:
    p = Program("evt_host_write", cycles=600)
    p.place(0, 0, ["wait 1 evt 2", "set pins, 1", "evt set 4", "set pins, 0"],
            LaneCfg(set_count=1))
    p.host_writes = [(50, R_EVT, [0x04]), (300, R_EVT, [0x14]), (450, R_FDLY, [0x0123])]
    return p


DIRECTED = [p_jmp, p_wait, p_in, p_out, p_pushpull, p_mov, p_evt, p_set_alu, p_sideset,
            p_divider, p_wrap, p_illegal, p_forced, p_owner, p_evt_host]


# ----------------------------------------------------------------------------- random

_RESERVED = {isa.OP_JMP: 0x0E0, isa.OP_WAIT: 0x070, isa.OP_IN: 0x0E0, isa.OP_OUT: 0x0E0,
             isa.OP_PUSHPULL: 0x0FF, isa.OP_MOV: 0x020, isa.OP_EVT: 0x1F8,
             isa.OP_SET: 0x0E0, isa.OP_ALU: 0x0E0}


def random_instr(rng: random.Random, lo: int, hi: int, reserved_p: float = 0.1) -> int:
    """One random legal instruction; jump targets mostly within [lo, hi]."""
    def addr():
        return rng.randint(lo, hi) if rng.random() < 0.95 else rng.randrange(IMEM_DEPTH)

    op = rng.choices(range(9), weights=[14, 5, 12, 12, 6, 14, 6, 14, 11])[0]
    if op == isa.OP_JMP:
        a = (rng.randrange(8) << 8) | addr()
    elif op == isa.OP_WAIT:
        src = rng.choices(range(5), weights=[4, 4, 4, 1, 3])[0]
        pol = rng.randrange(2)
        if src == 3 and rng.random() < 0.8:
            pol = 0  # no TDC events in the DUT test: pol 1 stalls forever
        idx = rng.randrange(4) if src == 2 and rng.random() < 0.8 else rng.randrange(16)
        a = (pol << 10) | (src << 7) | idx
    elif op == isa.OP_IN:
        a = (rng.choice([0, 1, 2, 3, 4, 6, 7]) << 8) | rng.randrange(32)
    elif op == isa.OP_OUT:
        dst = rng.choices(range(8), weights=[5, 4, 4, 2, 3, 1, 2, 1])[0]
        a = (dst << 8) | rng.randrange(32)
    elif op == isa.OP_PUSHPULL:
        # block bit mostly 0: blocking with nobody draining/filling stalls forever
        a = (rng.randrange(4) << 9) | (int(rng.random() < 0.25) << 8)
    elif op == isa.OP_MOV:
        dst = rng.choices(range(7), weights=[4, 4, 4, 1, 1, 3, 3])[0]
        a = (dst << 8) | (rng.randrange(3) << 6) | rng.randrange(13)
    elif op == isa.OP_EVT:
        a = (rng.randrange(2) << 10) | (int(rng.random() < 0.15) << 9) | rng.randrange(4 if rng.random() < 0.8 else 8)
    elif op == isa.OP_SET:
        a = (rng.choice([0, 1, 2, 4]) << 8) | rng.randrange(32)
    else:
        a = (rng.randrange(6) << 8) | rng.randrange(32)
    if rng.random() < reserved_p:
        a |= rng.randrange(0x800) & _RESERVED[op]
    sd = rng.randrange(32) if rng.random() < 0.25 else rng.randrange(4)
    w = isa.word(op, a, sd)
    assert not isa.is_illegal(w)
    return w


def random_program(seed: int, cycles: int = 2000) -> Program:
    rng = random.Random(seed)
    p = Program(f"random_{seed}", cycles=cycles, input_seed=seed ^ 0x5A5A,
                input_activity=rng.choice([0.02, 0.1, 0.3]),
                ext_activity=rng.choice([0.0, 0.02, 0.1]))
    mask = 15 if rng.random() < 0.5 else rng.randrange(1, 16)
    # v1.5: 32 IMEM words split into 4 disjoint blocks of random length (>= 3 each)
    cuts = sorted(rng.randint(0, IMEM_DEPTH - 12) for _ in range(3))
    lengths = [a - b + 3 for a, b in zip(cuts + [IMEM_DEPTH - 12], [0] + cuts)]
    bases = [sum(lengths[:n]) for n in range(4)]
    for n in range(4):
        base, length = bases[n], lengths[n]
        for i in range(length):
            p.imem[base + i] = random_instr(rng, base, base + length - 1)
        cfg = LaneCfg(
            clkdiv_int=rng.choices([1, 2, 3, 5], weights=[8, 2, 1, 1])[0],
            clkdiv_frac=rng.randrange(256) if rng.random() < 0.3 else 0,
            jmp_pin=rng.randrange(16),
            autopush=rng.random() < 0.25, autopull=rng.random() < 0.25,
            in_shr=rng.random() < 0.5, out_shr=rng.random() < 0.5,
            push_thr=rng.randrange(32), pull_thr=rng.randrange(32),
            side_en=rng.random() < 0.4, side_pindir=rng.random() < 0.2,
            out_base=rng.randrange(16), out_count=rng.randrange(32),
            set_base=rng.randrange(16), set_count=rng.randrange(8),
            in_base=rng.randrange(16), side_base=rng.randrange(16),
            side_count=rng.randrange(8) if rng.random() < 0.6 else 0,
            start=base + rng.randrange(length),
            wrap_bottom=base + rng.randrange(length),
            wrap_top=base + rng.randrange(length),
        )
        if cfg.wrap_top < cfg.wrap_bottom:
            cfg.wrap_top, cfg.wrap_bottom = cfg.wrap_bottom, cfg.wrap_top
        # unused WRAP field bit 5 (stored and read back, ignored by the PC logic)
        if rng.random() < 0.2:
            cfg.wrap_top |= 32
        if rng.random() < 0.2:
            cfg.wrap_bottom |= 32
        p.lanes[n] = cfg
        p.tx[n] = [rng.randrange(65536) for _ in range(rng.randint(0, 4))]
    p.en_mask = mask
    p.globals_ = {R_OWNER_LO: rng.randrange(65536), R_OWNER_HI: rng.randrange(65536),
                  R_EVT: rng.randrange(256)}
    p.seed_info = f"seed={seed}"
    return p
