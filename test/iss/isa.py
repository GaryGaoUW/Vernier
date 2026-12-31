"""Vernier lane ISA: encoder, text assembler (one line) and disassembler.

Written from docs/spec.md §5 (v1.1) only, independently of tools/vasm. Any
difference between this encoder and vasm output is a finding to report.

Word layout (20 bit):  [19:16] op | [15:11] side/delay | [10:0] args.

Text syntax accepted by `asm()` and produced by `disasm()` (one instruction):

    jmp [COND,] ADDR            COND: !x x-- !y y-- x!=y pin !osre
    wait POL SRC IDX            SRC: gpio pin evt tdc time   (time: IDX optional)
    in SRC, N                   SRC: pins x y null tb isr osr
    out DST, N                  DST: pins x y null pindirs pc isr fdly
    push [iffull] [block|noblock]
    pull [ifempty] [block|noblock]
    mov DST, [~|::]SRC          DST: pins x y fdly pc isr osr
                                SRC: pins x y null status isr osr tb
                                     tdcc0 tdcf0 tdcc1 tdcf1 evts
    evt set IDX [wait] | evt clr IDX
    set DST, IMM                DST: pins x y pindirs
    add x, y | sub x, y | add x, IMM | sub x, IMM | add y, IMM | sub y, IMM
    .word 0xNNNNN               raw word (also used by disasm for illegal words)
  followed by optional ` side V` and/or ` [D]`.

Bit counts N are 1..16. SPEC-AMBIGUITY: the spec says field value 0 *and* 16
both mean 16; this encoder emits 16 as 0 (PIO convention). vasm may choose 16.
"""

from __future__ import annotations

import re

OP_JMP, OP_WAIT, OP_IN, OP_OUT, OP_PUSHPULL, OP_MOV, OP_EVT, OP_SET, OP_ALU = range(9)

JMP_CONDS = ["", "!x", "x--", "!y", "y--", "x!=y", "pin", "!osre"]
WAIT_SRCS = ["gpio", "pin", "evt", "tdc", "time"]  # 5..7 illegal
IN_SRCS = ["pins", "x", "y", "null", "tb", None, "isr", "osr"]  # 5 illegal
OUT_DSTS = ["pins", "x", "y", "null", "pindirs", "pc", "isr", "fdly"]
MOV_DSTS = ["pins", "x", "y", "fdly", "pc", "isr", "osr"]  # 7 illegal
MOV_SRCS = ["pins", "x", "y", "null", "status", "isr", "osr", "tb",
            "tdcc0", "tdcf0", "tdcc1", "tdcf1", "evts"]  # 13..31 illegal
MOV_OPS = ["", "~", "::"]  # 3 illegal
SET_DSTS = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}  # 3, 5..7 illegal
SET_DST_NAMES = {v: k for k, v in SET_DSTS.items()}
# ALU fn -> (mnemonic, dst, src) where src None = imm
ALU_FNS = [("add", "x", "y"), ("sub", "x", "y"), ("add", "x", None),
           ("sub", "x", None), ("add", "y", None), ("sub", "y", None)]


class EncodeError(ValueError):
    pass


def _chk(name: str, v: int, lo: int, hi: int) -> int:
    if not isinstance(v, int) or not lo <= v <= hi:
        raise EncodeError(f"{name}={v!r} out of range {lo}..{hi}")
    return v


def _idx(table, name, what):
    try:
        i = table.index(name)
    except ValueError:
        raise EncodeError(f"unknown {what} {name!r}") from None
    if name is None:
        raise EncodeError(f"illegal {what}")
    return i


def _n(n: int) -> int:
    _chk("n", n, 1, 16)
    return 0 if n == 16 else n


def word(op: int, args: int, sd: int = 0) -> int:
    """Raw word from fields."""
    _chk("op", op, 0, 15)
    _chk("sd", sd, 0, 31)
    _chk("args", args, 0, 0x7FF)
    return (op << 16) | (sd << 11) | args


def sidedelay(side: int | None = None, delay: int = 0, side_count: int = 0,
              side_en: bool = False) -> int:
    """Build the [15:11] field for a lane with SIDE_COUNT=side_count, SIDE_EN=side_en."""
    S = min(side_count, 5)
    dbits = 5 - S
    _chk("delay", delay, 0, (1 << dbits) - 1)
    if side is None:
        # Missing side-set with SIDE_EN=0 encodes side value 0 (what hardware does
        # with a zero field); a real assembler may reject it instead.
        side_field = 0
    else:
        nb = S - 1 if side_en else S
        if S == 0:
            raise EncodeError("side-set used but SIDE_COUNT=0")
        _chk("side", side, 0, (1 << max(nb, 0)) - 1)
        side_field = side | ((1 << (S - 1)) if side_en else 0)
    return (side_field << dbits) | delay


# ---- structured encoders ----------------------------------------------------

def jmp(addr: int, cond: str = "", sd: int = 0) -> int:
    return word(OP_JMP, (_idx(JMP_CONDS, cond, "jmp cond") << 8) | _chk("addr", addr, 0, 31), sd)


def wait(pol: int, src: str, idx: int = 0, sd: int = 0) -> int:
    s = _idx(WAIT_SRCS, src, "wait src")
    return word(OP_WAIT, (_chk("pol", pol, 0, 1) << 10) | (s << 7) | _chk("idx", idx, 0, 15), sd)


def in_(src: str, n: int, sd: int = 0) -> int:
    return word(OP_IN, (_idx(IN_SRCS, src, "in src") << 8) | _n(n), sd)


def out(dst: str, n: int, sd: int = 0) -> int:
    return word(OP_OUT, (_idx(OUT_DSTS, dst, "out dst") << 8) | _n(n), sd)


def push(iffull: bool = False, block: bool = True, sd: int = 0) -> int:
    return word(OP_PUSHPULL, (int(iffull) << 9) | (int(block) << 8), sd)


def pull(ifempty: bool = False, block: bool = True, sd: int = 0) -> int:
    return word(OP_PUSHPULL, (1 << 10) | (int(ifempty) << 9) | (int(block) << 8), sd)


def mov(dst: str, src: str, op: str = "", sd: int = 0) -> int:
    d = _idx(MOV_DSTS, dst, "mov dst")
    s = _idx(MOV_SRCS, src, "mov src")
    o = _idx(MOV_OPS, op, "mov op")
    return word(OP_MOV, (d << 8) | (o << 6) | s, sd)


def evt(action: str, idx: int, wait_: bool = False, sd: int = 0) -> int:
    if action not in ("set", "clr"):
        raise EncodeError(f"evt action {action!r}")
    return word(OP_EVT, (int(action == "clr") << 10) | (int(wait_) << 9) | _chk("idx", idx, 0, 7), sd)


def set_(dst: str, imm: int, sd: int = 0) -> int:
    if dst not in SET_DSTS:
        raise EncodeError(f"set dst {dst!r}")
    return word(OP_SET, (SET_DSTS[dst] << 8) | _chk("imm", imm, 0, 31), sd)


def alu(mnem: str, dst: str, src, sd: int = 0) -> int:
    if isinstance(src, int):
        key, imm = (mnem, dst, None), _chk("imm", src, 0, 31)
    else:
        key, imm = (mnem, dst, src), 0
    if key not in ALU_FNS:
        raise EncodeError(f"alu {mnem} {dst}, {src}")
    return word(OP_ALU, (ALU_FNS.index(key) << 8) | imm, sd)


def encode(mnemonic: str, *operands, sd: int = 0, **kw) -> int:
    """Dispatcher: encode('jmp', 5, cond='x--'), encode('add', 'x', 3), ..."""
    m = mnemonic.lower()
    table = {"jmp": jmp, "wait": wait, "in": in_, "out": out, "push": push, "pull": pull,
             "mov": mov, "evt": evt, "set": set_}
    if m in ("add", "sub"):
        return alu(m, *operands, sd=sd)
    if m not in table:
        raise EncodeError(f"unknown mnemonic {mnemonic!r}")
    return table[m](*operands, sd=sd, **kw)


# ---- text assembler (single line) ---------------------------------------------

_SD_RE = re.compile(r"\[\s*(\w+)\s*\]\s*$")
_SIDE_RE = re.compile(r"\bside\s+(\w+)\s*$")


def _num(t: str) -> int:
    try:
        return int(t, 0)
    except ValueError:
        raise EncodeError(f"bad number {t!r}") from None


def asm(line: str, side_count: int = 0, side_en: bool = False) -> int:
    text = line.split(";")[0].strip()
    delay = 0
    side = None
    m = _SD_RE.search(text)
    if m:
        delay = _num(m.group(1))
        text = text[: m.start()].strip()
    m = _SIDE_RE.search(text)
    if m:
        side = _num(m.group(1))
        text = text[: m.start()].strip()
    toks = [t for t in re.split(r"[,\s]+", text) if t]
    if not toks:
        raise EncodeError("empty line")
    if toks[0] == ".word":
        if side is not None or delay:
            raise EncodeError(".word takes no side/delay")
        return _chk("word", _num(toks[1]), 0, 0xFFFFF)
    sd = sidedelay(side, delay, side_count, side_en)
    mn, ops = toks[0].lower(), toks[1:]
    if mn == "jmp":
        if len(ops) == 1:
            return jmp(_num(ops[0]), "", sd)
        return jmp(_num(ops[1]), ops[0], sd)
    if mn == "wait":
        idx = _num(ops[2]) if len(ops) > 2 else 0
        return wait(_num(ops[0]), ops[1], idx, sd)
    if mn in ("in", "out"):
        return (in_ if mn == "in" else out)(ops[0], _num(ops[1]), sd)
    if mn in ("push", "pull"):
        cond = ("iffull" if mn == "push" else "ifempty") in ops
        block = "noblock" not in ops
        for o in ops:
            if o not in ("iffull", "ifempty", "block", "noblock"):
                raise EncodeError(f"bad {mn} option {o!r}")
        return (push if mn == "push" else pull)(cond, block, sd)
    if mn == "mov":
        src = ops[1]
        op = ""
        for p, name in (("::", "::"), ("~", "~"), ("!", "~")):
            if src.startswith(p):
                op, src = name, src[len(p):]
                break
        return mov(ops[0], src, op, sd)
    if mn == "evt":
        return evt(ops[0], _num(ops[1]), len(ops) > 2 and ops[2] == "wait", sd)
    if mn == "set":
        return set_(ops[0], _num(ops[1]), sd)
    if mn in ("add", "sub"):
        src = ops[1]
        return alu(mn, ops[0], src if src in ("x", "y") else _num(src), sd)
    raise EncodeError(f"unknown mnemonic {mn!r}")


def assemble(lines, side_count: int = 0, side_en: bool = False) -> list[int]:
    """Assemble a list of lines (blank/comment lines skipped; ints pass through)."""
    out_ = []
    for ln in lines:
        if isinstance(ln, int):
            out_.append(ln)
        elif ln.split(";")[0].strip():
            out_.append(asm(ln, side_count, side_en))
    return out_


# ---- disassembler ------------------------------------------------------------

def nbits(field: int) -> int:
    """Effective bit count of a 5-bit n field (0 and 17..31 mean 16)."""
    return field if 1 <= field <= 16 else 16


def is_illegal(w: int) -> bool:
    op = (w >> 16) & 15
    a = w & 0x7FF
    if op >= 9:
        return True
    if op == OP_WAIT:
        return ((a >> 7) & 7) >= 5
    if op == OP_IN:
        return ((a >> 8) & 7) == 5
    if op == OP_MOV:
        return ((a >> 6) & 3) == 3 or (a & 31) >= 13 or ((a >> 8) & 7) == 7
    if op == OP_SET:
        return ((a >> 8) & 7) in (3, 5, 6, 7)
    if op == OP_ALU:
        return ((a >> 8) & 7) >= 6
    return False


def disasm(w: int, side_count: int = 0, side_en: bool = False) -> str:
    w &= 0xFFFFF
    if is_illegal(w):
        return f".word 0x{w:05x} ; illegal"
    op = (w >> 16) & 15
    a = w & 0x7FF
    if op == OP_JMP:
        c = JMP_CONDS[(a >> 8) & 7]
        s = f"jmp {c + ', ' if c else ''}{a & 31}"
    elif op == OP_WAIT:
        s = f"wait {(a >> 10) & 1} {WAIT_SRCS[(a >> 7) & 7]} {a & 15}"
    elif op == OP_IN:
        s = f"in {IN_SRCS[(a >> 8) & 7]}, {nbits(a & 31)}"
    elif op == OP_OUT:
        s = f"out {OUT_DSTS[(a >> 8) & 7]}, {nbits(a & 31)}"
    elif op == OP_PUSHPULL:
        isp = (a >> 10) & 1
        parts = ["pull" if isp else "push"]
        if (a >> 9) & 1:
            parts.append("ifempty" if isp else "iffull")
        parts.append("block" if (a >> 8) & 1 else "noblock")
        s = " ".join(parts)
    elif op == OP_MOV:
        s = f"mov {MOV_DSTS[(a >> 8) & 7]}, {MOV_OPS[(a >> 6) & 3]}{MOV_SRCS[a & 31]}"
    elif op == OP_EVT:
        if (a >> 10) & 1:
            s = f"evt clr {a & 7}"
        else:
            s = f"evt set {a & 7}" + (" wait" if (a >> 9) & 1 else "")
    elif op == OP_SET:
        s = f"set {SET_DST_NAMES[(a >> 8) & 7]}, {a & 31}"
    else:  # ALU
        mn, dst, src = ALU_FNS[(a >> 8) & 7]
        s = f"{mn} {dst}, {src if src else a & 31}"
    field = (w >> 11) & 31
    S = min(side_count, 5)
    side_field = field >> (5 - S) if S else 0
    delay = field & ((1 << (5 - S)) - 1)
    if S:
        if side_en:
            if (side_field >> (S - 1)) & 1:
                s += f" side {side_field & ((1 << (S - 1)) - 1)}"
        else:
            s += f" side {side_field}"
    if delay:
        s += f" [{delay}]"
    return s
