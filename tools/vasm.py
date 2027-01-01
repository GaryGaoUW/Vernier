#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""vasm: assembler for the Vernier protocol engine (docs/spec.md §5, §10).

Usage:
    python tools/vasm.py prog.vasm -o prog.json [--listing] [--sysclk 50e6]

Source syntax (one statement per line, comments start with ';' or '//'):

    .define BAUD 115200
    .program uart_tx
    .side_set 1 opt            ; side-set bits [opt] [pindirs]
    .origin 0                  ; optional fixed IMEM address
    .wrap_target
        pull block      side 1
        set x, 7        side 0 [7]
    loop:
        out pins, 1
        jmp x--, loop          [6]
    .wrap
    .lane 0 clkdiv=SYSCLK/(BAUD*8) out_base=0 out_count=1 side_base=0 owns=0
    .init set pins, 1          ; forced instruction run by the loader before enable
    .tdc 0 src=8 owner=0 window=243 en=1
    .fdly en=1 tap=0

Each statement uses the .define values in effect at its own line.
Several files can be assembled into one image: vasm.py a.vasm b.vasm -o img.json

Output: JSON image {"imem": [...], "regs": [...], "init": [...], "enable_mask": n}.
"""

from __future__ import annotations

import argparse
import ast
import json
import operator
import re
import sys
from dataclasses import dataclass, field

IMEM_DEPTH = 32
NLANES = 4
NTDC = 2

# ----------------------------------------------------------------------------
# Encoding tables (spec §5)
# ----------------------------------------------------------------------------
OP = {"jmp": 0, "wait": 1, "in": 2, "out": 3, "pushpull": 4, "mov": 5,
      "evt": 6, "set": 7, "alu": 8}
JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5,
            "pin": 6, "!osre": 7}
WAIT_SRC = {"gpio": 0, "pin": 1, "evt": 2, "tdc": 3, "time": 4}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "tb": 4, "isr": 6, "osr": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5,
           "isr": 6, "fdly": 7}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "fdly": 3, "pc": 4, "isr": 5, "osr": 6}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 4, "isr": 5,
           "osr": 6, "tb": 7, "tdcc0": 8, "tdcf0": 9, "tdcc1": 10,
           "tdcf1": 11, "evts": 12}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}

# Register map (spec §3)
REG_CTRL, REG_OWNER_LO, REG_OWNER_HI, REG_FDLY, REG_RO = 0x01, 0x04, 0x05, 0x08, 0x09
LANE_BASE = 0x10
TDC_BASE = 0x50


class AsmError(Exception):
    def __init__(self, file: str, line: int, msg: str):
        super().__init__(f"{file}:{line}: error: {msg}")


# ----------------------------------------------------------------------------
# Safe expression evaluation
# ----------------------------------------------------------------------------
_BINOPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
           ast.Div: operator.truediv, ast.FloorDiv: operator.floordiv,
           ast.Mod: operator.mod, ast.LShift: operator.lshift,
           ast.RShift: operator.rshift, ast.BitOr: operator.or_,
           ast.BitAnd: operator.and_, ast.BitXor: operator.xor}


def _eval(node, names):
    if isinstance(node, ast.Expression):
        return _eval(node.body, names)
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
        return node.value
    if isinstance(node, ast.Name):
        if node.id not in names:
            raise ValueError(f"unknown symbol '{node.id}'")
        return names[node.id]
    if isinstance(node, ast.BinOp) and type(node.op) in _BINOPS:
        return _BINOPS[type(node.op)](_eval(node.left, names), _eval(node.right, names))
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd, ast.Invert)):
        v = _eval(node.operand, names)
        return -v if isinstance(node.op, ast.USub) else (~v if isinstance(node.op, ast.Invert) else v)
    raise ValueError("unsupported expression")


def evaluate(expr: str, names: dict):
    try:
        return _eval(ast.parse(expr.strip(), mode="eval"), names)
    except SyntaxError:
        raise ValueError(f"bad expression '{expr}'")


# ----------------------------------------------------------------------------
# Data model
# ----------------------------------------------------------------------------
@dataclass
class Stmt:
    line: int
    text: str
    addr: int = 0
    defs: dict | None = None     # .define values in effect at this line


@dataclass
class Program:
    name: str
    line: int
    side_count: int = 0      # total side-set field width incl. enable bit
    side_opt: bool = False
    side_pindirs: bool = False
    origin: int | None = None
    stmts: list = field(default_factory=list)
    labels: dict = field(default_factory=dict)
    wrap_target: int | None = None
    wrap: int | None = None
    base: int = 0
    lanes: list = field(default_factory=list)  # (lane, opts, line, defs)
    inits: list = field(default_factory=list)  # Stmt, executed as forced instructions


@dataclass
class Image:
    imem: list
    regs: list
    init: list          # [{"lane", "word"}]: forced instructions run before enable
    enable_mask: int
    listing: list
    warnings: list


# ----------------------------------------------------------------------------
# Assembler
# ----------------------------------------------------------------------------
class Assembler:
    def __init__(self, filename: str, sysclk: float = 50e6):
        self.file = filename
        self.defines = {"SYSCLK": sysclk}
        self.programs: list[Program] = []
        self.tdc: dict[int, tuple] = {}
        self.fdly: tuple | None = None
        self.ro: tuple | None = None
        self.warnings: list[str] = []
        self.cli_defines: set[str] = set()
        self._ctx: dict | None = None   # define snapshot used by _num

    def err(self, line, msg):
        return AsmError(self.file, line, msg)

    def warn(self, line, msg):
        self.warnings.append(f"{self.file}:{line}: warning: {msg}")

    # ---------------- pass 1 ----------------
    def parse(self, source: str, final: bool = True):
        cur: Program | None = None
        for ln, raw in enumerate(source.splitlines(), 1):
            text = re.split(r";|//", raw, maxsplit=1)[0].strip()
            if not text:
                continue
            m = re.match(r"^([A-Za-z_]\w*)\s*:\s*(.*)$", text)
            if m and not text.startswith("."):
                if cur is None:
                    raise self.err(ln, "label outside .program")
                lab = m.group(1)
                if lab in cur.labels:
                    raise self.err(ln, f"duplicate label '{lab}'")
                cur.labels[lab] = len(cur.stmts)
                text = m.group(2).strip()
                if not text:
                    continue
            if text.startswith("."):
                parts = text.split()
                d = parts[0].lower()
                args = parts[1:]
                if d == ".define":
                    if len(args) < 2:
                        raise self.err(ln, ".define needs NAME VALUE")
                    if args[0] in self.cli_defines:
                        continue  # command-line -D overrides source defaults
                    try:
                        self.defines[args[0]] = evaluate(" ".join(args[1:]), self.defines)
                    except ValueError as e:
                        raise self.err(ln, str(e))
                elif d == ".program":
                    if len(args) != 1:
                        raise self.err(ln, ".program needs a name")
                    cur = Program(args[0], ln)
                    self.programs.append(cur)
                elif d in (".tdc", ".fdly", ".ro"):
                    self._parse_periph(d, args, ln)
                else:
                    if cur is None:
                        raise self.err(ln, f"{d} outside .program")
                    self._parse_prog_directive(cur, d, args, ln)
            else:
                if cur is None:
                    raise self.err(ln, "instruction outside .program")
                cur.stmts.append(Stmt(ln, text, defs=dict(self.defines)))
        if final and not self.programs:
            raise self.err(1, "no .program found")

    def _kv(self, args, ln, start=0):
        out = {}
        for a in args[start:]:
            if "=" not in a:
                raise self.err(ln, f"expected key=value, got '{a}'")
            k, v = a.split("=", 1)
            out[k.lower()] = v
        return out

    def _num(self, s, ln, what="value"):
        try:
            v = evaluate(s, self._ctx if self._ctx is not None else self.defines)
        except ValueError as e:
            raise self.err(ln, f"{what}: {e}")
        return v

    def _int(self, s, ln, lo, hi, what):
        v = self._num(s, ln, what)
        if isinstance(v, float):
            if not v.is_integer():
                raise self.err(ln, f"{what} must be an integer, got {v}")
            v = int(v)
        if not lo <= v <= hi:
            raise self.err(ln, f"{what} {v} out of range {lo}..{hi}")
        return v

    def _parse_prog_directive(self, p: Program, d, args, ln):
        if d == ".side_set":
            if not args:
                raise self.err(ln, ".side_set needs a bit count")
            n = self._int(args[0], ln, 0, 5, "side-set count")
            flags = [a.lower() for a in args[1:]]
            for f in flags:
                if f not in ("opt", "pindirs"):
                    raise self.err(ln, f"unknown .side_set flag '{f}'")
            p.side_opt = "opt" in flags
            p.side_pindirs = "pindirs" in flags
            p.side_count = n + (1 if p.side_opt else 0)
            if p.side_count > 5:
                raise self.err(ln, "side-set field (count + opt bit) exceeds 5 bits")
        elif d == ".origin":
            p.origin = self._int(args[0], ln, 0, IMEM_DEPTH - 1, "origin")
        elif d == ".wrap_target":
            p.wrap_target = len(p.stmts)
        elif d == ".wrap":
            if not p.stmts:
                raise self.err(ln, ".wrap before any instruction")
            p.wrap = len(p.stmts) - 1
        elif d == ".lane":
            if not args:
                raise self.err(ln, ".lane needs a lane number")
            lane = self._int(args[0], ln, 0, NLANES - 1, "lane")
            p.lanes.append((lane, self._kv(args, ln, 1), ln, dict(self.defines)))
        elif d == ".word":
            p.stmts.append(Stmt(ln, ".word " + " ".join(args), defs=dict(self.defines)))
        elif d == ".init":
            if not args:
                raise self.err(ln, ".init needs an instruction")
            p.inits.append(Stmt(ln, " ".join(args), defs=dict(self.defines)))
        else:
            raise self.err(ln, f"unknown directive {d}")

    def _parse_periph(self, d, args, ln):
        if d == ".tdc":
            if not args:
                raise self.err(ln, ".tdc needs a channel number")
            ch = self._int(args[0], ln, 0, NTDC - 1, "TDC channel")
            self.tdc[ch] = (self._kv(args, ln, 1), ln, dict(self.defines))
        elif d == ".fdly":
            self.fdly = (self._kv(args, ln), ln, dict(self.defines))
        else:
            self.ro = (self._kv(args, ln), ln, dict(self.defines))

    # ---------------- layout ----------------
    def layout(self):
        used = [None] * IMEM_DEPTH
        nxt = 0
        for p in self.programs:
            n = len(p.stmts)
            base = p.origin if p.origin is not None else nxt
            if base + n > IMEM_DEPTH:
                raise self.err(p.line, f"program '{p.name}' ({n} instructions at {base}) "
                                       f"does not fit in IMEM ({IMEM_DEPTH} words); "
                                       f"total requested exceeds by {base + n - IMEM_DEPTH}")
            for a in range(base, base + n):
                if used[a] is not None:
                    raise self.err(p.line, f"program '{p.name}' overlaps '{used[a]}' at address {a}")
                used[a] = p.name
            p.base = base
            for i, s in enumerate(p.stmts):
                s.addr = base + i
            nxt = base + n

    # ---------------- encoding ----------------
    def _split_suffix(self, p: Program, s: Stmt):
        """Strip 'side v' and '[d]' suffixes; return (core, side, delay)."""
        text = s.text
        delay = None
        side = None
        m = re.search(r"\[([^\]]+)\]\s*$", text)
        if m:
            delay = m.group(1)
            text = text[:m.start()].rstrip()
        m = re.search(r"\bside\s+(\S+)\s*$", text, re.IGNORECASE)
        if m:
            side = m.group(1)
            text = text[:m.start()].rstrip()
        if delay is None:
            m = re.search(r"\[([^\]]+)\]\s*$", text)
            if m:
                delay = m.group(1)
                text = text[:m.start()].rstrip()
        return text, side, delay

    def _sd_field(self, p: Program, s: Stmt, side, delay):
        S = p.side_count
        dbits = 5 - S
        dmax = (1 << dbits) - 1
        dval = 0
        if delay is not None:
            dval = self._int(delay, s.line, 0, 10**9, "delay")
            if dval > dmax:
                raise self.err(s.line, f"delay {dval} exceeds maximum {dmax} "
                                       f"({dbits} delay bits left after {S} side-set bits)")
        sval = 0
        if side is not None:
            if S == 0:
                raise self.err(s.line, "'side' used but .side_set is 0/absent")
            vbits = S - (1 if p.side_opt else 0)
            v = self._int(side, s.line, 0, 10**9, "side-set value")
            if v >= (1 << vbits):
                raise self.err(s.line, f"side-set value {v} does not fit in {vbits} bit(s)")
            sval = ((1 << (S - 1)) | v) if p.side_opt else v
        elif S > 0 and not p.side_opt:
            raise self.err(s.line, "side-set is mandatory on every instruction "
                                   "(declare '.side_set N opt' to make it optional)")
        return (sval << dbits) | dval

    def _target(self, p: Program, tok, s: Stmt):
        if tok in p.labels:
            return p.base + p.labels[tok]
        try:
            v = self._int(tok, s.line, 0, IMEM_DEPTH - 1, "jump target")
        except AsmError:
            raise self.err(s.line, f"unknown label '{tok}'")
        return v

    def _bitcount(self, tok, s):
        n = self._int(tok, s.line, 1, 16, "bit count")
        return 0 if n == 16 else n

    def encode(self, p: Program, s: Stmt) -> int:
        self._ctx = s.defs
        try:
            return self._encode(p, s)
        finally:
            self._ctx = None

    def _encode(self, p: Program, s: Stmt) -> int:
        if s.text.startswith(".word"):
            return self._int(s.text[5:], s.line, 0, (1 << 20) - 1, ".word")
        core, side, delay = self._split_suffix(p, s)
        sd = self._sd_field(p, s, side, delay)
        toks = core.replace(",", " , ").split()
        if not toks:
            raise self.err(s.line, "empty instruction")
        mn = toks[0].lower()
        ops = [t for t in " ".join(toks[1:]).split(",")]
        ops = [o.strip() for o in ops if o.strip() != ""] if len(toks) > 1 else []
        args = 0
        op = None
        L = s.line

        def need(n):
            if len(ops) != n:
                raise self.err(L, f"'{mn}' expects {n} operand(s), got {len(ops)}")

        def lookup(table, key, what):
            k = key.lower()
            if k not in table:
                raise self.err(L, f"invalid {what} '{key}' (valid: {', '.join(table)})")
            return table[k]

        if mn == "jmp":
            op = OP["jmp"]
            if len(ops) == 1:
                cond, tgt = "", ops[0]
            elif len(ops) == 2:
                cond, tgt = ops[0].replace(" ", "").lower(), ops[1]
            else:
                raise self.err(L, "jmp expects [cond,] target")
            args = (lookup(JMP_COND, cond, "jmp condition") << 8) | self._target(p, tgt, s)
        elif mn == "wait":
            op = OP["wait"]
            w = core.split()[1:]
            if len(w) == 1 and w[0].lower() == "time":
                pol, src, idx = 1, WAIT_SRC["time"], 0
            elif len(w) == 3:
                pol = self._int(w[0], L, 0, 1, "wait polarity")
                src = lookup(WAIT_SRC, w[1], "wait source")
                hi = {0: 15, 1: 15, 2: 7, 3: NTDC - 1, 4: 0}[src]
                idx = self._int(w[2], L, 0, hi, "wait index")
            else:
                raise self.err(L, "wait expects '<pol> <gpio|pin|evt|tdc> <idx>' or 'time'")
            args = (pol << 10) | (src << 7) | idx
        elif mn == "in":
            op = OP["in"]
            need(2)
            args = (lookup(IN_SRC, ops[0], "in source") << 8) | self._bitcount(ops[1], s)
        elif mn == "out":
            op = OP["out"]
            need(2)
            args = (lookup(OUT_DST, ops[0], "out destination") << 8) | self._bitcount(ops[1], s)
        elif mn in ("push", "pull"):
            op = OP["pushpull"]
            fl = [t.lower() for t in core.split()[1:]]
            iff = "iffull" if mn == "push" else "ifempty"
            for f in fl:
                if f not in (iff, "block", "noblock"):
                    raise self.err(L, f"invalid {mn} flag '{f}'")
            block = 0 if "noblock" in fl else 1
            args = ((1 if mn == "pull" else 0) << 10) | ((1 if iff in fl else 0) << 9) | (block << 8)
        elif mn == "mov":
            op = OP["mov"]
            need(2)
            src = ops[1].replace(" ", "")
            mop = 0
            if src.startswith("::"):
                mop, src = 2, src[2:]
            elif src[:1] in ("!", "~"):
                mop, src = 1, src[1:]
            args = (lookup(MOV_DST, ops[0], "mov destination") << 8) | (mop << 6) | \
                lookup(MOV_SRC, src, "mov source")
        elif mn == "nop":
            op = OP["mov"]
            if ops:
                raise self.err(L, "nop takes no operands")
            args = (MOV_DST["y"] << 8) | MOV_SRC["y"]
        elif mn == "evt":
            op = OP["evt"]
            w = [t.lower() for t in core.split()[1:]]
            if len(w) < 2 or w[0] not in ("set", "clr"):
                raise self.err(L, "evt expects 'set <k> [wait]' or 'clr <k>'")
            k = self._int(w[1], L, 0, 7, "event index")
            wait = len(w) == 3 and w[2] == "wait"
            if len(w) > 3 or (len(w) == 3 and not wait) or (wait and w[0] == "clr"):
                raise self.err(L, "evt expects 'set <k> [wait]' or 'clr <k>'")
            args = ((1 if w[0] == "clr" else 0) << 10) | ((1 if wait else 0) << 9) | k
        elif mn == "set":
            op = OP["set"]
            need(2)
            args = (lookup(SET_DST, ops[0], "set destination") << 8) | \
                self._int(ops[1], L, 0, 31, "set value")
        elif mn in ("add", "sub"):
            op = OP["alu"]
            need(2)
            dst, rhs = ops[0].lower(), ops[1].strip()
            if dst == "x" and rhs.lower() == "y":
                fn, imm = (0 if mn == "add" else 1), 0
            elif dst in ("x", "y"):
                imm = self._int(rhs, L, 0, 31, "immediate")
                fn = {("x", "add"): 2, ("x", "sub"): 3, ("y", "add"): 4, ("y", "sub"): 5}[(dst, mn)]
            else:
                raise self.err(L, f"{mn} expects 'x, y' or 'x|y, imm5'")
            args = (fn << 8) | imm
        else:
            raise self.err(L, f"unknown instruction '{mn}'")
        return (op << 16) | (sd << 11) | args

    # ---------------- configuration ----------------
    def _clkdiv(self, expr, ln):
        v = self._num(expr, ln, "clkdiv")
        if not 1.0 <= v <= 65536 + 255 / 256:
            raise self.err(ln, f"clkdiv {v:.4f} out of range 1.0 .. 65536.996 "
                               f"(lane cannot run faster than the system clock)")
        q = round(v * 256)
        if q > 65536 * 256 + 255:
            q = 65536 * 256 + 255
        ival, frac = q >> 8, q & 0xFF
        actual = q / 256
        err_ppm = (actual - v) / v * 1e6
        if abs(err_ppm) > 1000:
            self.warn(ln, f"clkdiv {v:.5f} quantised to {actual:.5f} ({err_ppm:+.0f} ppm)")
        return (0 if ival == 65536 else ival), frac, actual

    def _pins(self, spec, ln):
        pins = set()
        for part in spec.split(","):
            part = part.strip()
            if "-" in part:
                a, b = part.split("-")
                lo, hi = self._int(a, ln, 0, 15, "pin"), self._int(b, ln, 0, 15, "pin")
                if hi < lo:
                    raise self.err(ln, f"empty pin range '{part}' (a-b is a range; "
                                       f"use a define for arithmetic)")
                pins.update(range(lo, hi + 1))
            elif part:
                pins.add(self._int(part, ln, 0, 15, "pin"))
        if 7 in pins:
            raise self.err(ln, "pin P7 has no output (uo_out[7] is the host MISO)")
        return pins

    def build(self) -> Image:
        self.parse_done = True
        self.layout()
        imem = []
        listing = []
        for p in self.programs:
            listing.append(f"; program {p.name} @ {p.base}")
            for s in p.stmts:
                w = self.encode(p, s)
                imem.append({"addr": s.addr, "word": w})
                listing.append(f"{s.addr:2d}: {w:05x}    {s.text}")

        regs = []
        inits = []
        owner = [None] * 16
        enable = 0
        lane_seen = {}
        for p in self.programs:
            for lane, o, ln, ldefs in p.lanes:
                self._ctx = ldefs
                if lane in lane_seen:
                    raise self.err(ln, f"lane {lane} already configured by program "
                                       f"'{lane_seen[lane]}'")
                lane_seen[lane] = p.name
                known = {"clkdiv", "out_base", "out_count", "set_base", "set_count",
                         "in_base", "side_base", "jmp_pin", "autopush", "autopull",
                         "in_shr", "out_shr", "push_thr", "pull_thr", "owns", "enable",
                         "start"}
                for k in o:
                    if k not in known:
                        raise self.err(ln, f"unknown .lane option '{k}'")
                g = lambda k, lo, hi, d=0: self._int(o[k], ln, lo, hi, k) if k in o else d
                ival, frac, _ = self._clkdiv(o.get("clkdiv", "1"), ln)
                wt = p.base + (p.wrap_target if p.wrap_target is not None else 0)
                wr = p.base + (p.wrap if p.wrap is not None else len(p.stmts) - 1)
                execctrl = (g("jmp_pin", 0, 15) << 12) | (wt << 6) | wr
                side_count = p.side_count
                if side_count and "side_base" not in o:
                    raise self.err(ln, "program uses side-set: .lane needs side_base=")
                shiftctrl = (g("autopush", 0, 1) | (g("autopull", 0, 1) << 1) |
                             (g("in_shr", 0, 1) << 2) | (g("out_shr", 0, 1) << 3) |
                             ((g("push_thr", 1, 16, 16) & 31) << 4) |
                             ((g("pull_thr", 1, 16, 16) & 31) << 9) |
                             ((1 if p.side_opt else 0) << 14) |
                             ((1 if p.side_pindirs else 0) << 15))
                pinctrl0 = (g("out_base", 0, 15) | (g("out_count", 0, 16) << 4) |
                            (g("set_base", 0, 15) << 9) | (g("set_count", 0, 5) << 13))
                pinctrl1 = g("in_base", 0, 15) | (g("side_base", 0, 15) << 4) | (side_count << 8)
                start = p.base + (self._target(p, o["start"], Stmt(ln, "")) - p.base
                                  if "start" in o else 0)
                if not p.base <= start < p.base + len(p.stmts):
                    raise self.err(ln, f"start={o['start']} is outside program "
                                       f"'{p.name}' (words {p.base}..{p.base + len(p.stmts) - 1})")
                b = LANE_BASE + 0x10 * lane
                regs += [{"addr": b + 0, "value": ival}, {"addr": b + 1, "value": frac},
                         {"addr": b + 2, "value": execctrl}, {"addr": b + 3, "value": shiftctrl},
                         {"addr": b + 4, "value": pinctrl0}, {"addr": b + 5, "value": pinctrl1},
                         {"addr": b + 6, "value": start}]
                if "owns" in o:
                    for pin in self._pins(o["owns"], ln):
                        if owner[pin] is not None and owner[pin] != lane:
                            raise self.err(ln, f"pin P{pin} already owned by lane {owner[pin]}")
                        owner[pin] = lane
                if g("enable", 0, 1, 1):
                    enable |= 1 << lane
                self._ctx = None
                for st in p.inits:
                    w = self.encode(p, st)
                    inits.append({"lane": lane, "word": w})
                    listing.append(f"init lane {lane}: {w:05x}    {st.text}")

        olo = sum(((owner[i] or 0) & 3) << (2 * i) for i in range(8))
        ohi = sum(((owner[8 + i] or 0) & 3) << (2 * i) for i in range(8))
        regs += [{"addr": REG_OWNER_LO, "value": olo}, {"addr": REG_OWNER_HI, "value": ohi}]

        for ch, (o, ln, tdefs) in sorted(self.tdc.items()):
            self._ctx = tdefs
            for k in o:
                if k not in ("src", "owner", "window", "en", "rise", "fall", "glitch", "freeze"):
                    raise self.err(ln, f"unknown .tdc option '{k}'")
            g = lambda k, lo, hi, d: self._int(o[k], ln, lo, hi, k) if k in o else d
            tctrl = (g("src", 0, 15, 7) | (g("en", 0, 1, 1) << 4) | (g("owner", 0, 3, 0) << 5) |
                     (g("freeze", 0, 1, 0) << 7) | (g("rise", 0, 1, 1) << 8) |
                     (g("fall", 0, 1, 1) << 9) | (g("glitch", 0, 1, 1) << 10))
            b = TDC_BASE + 8 * ch
            regs += [{"addr": b + 1, "value": g("window", 1, 383, 383)},
                     {"addr": b + 0, "value": tctrl}]
        if self.fdly:
            o, ln, self._ctx = self.fdly
            g = lambda k, lo, hi, d: self._int(o[k], ln, lo, hi, k) if k in o else d
            regs.append({"addr": REG_FDLY, "value": (g("en", 0, 1, 1) << 15) | g("tap", 0, 383, 0)})
        if self.ro:
            o, ln, self._ctx = self.ro
            regs.append({"addr": REG_RO, "value": self._int(o.get("en", "1"), ln, 0, 1, "en")})

        self._ctx = None
        return Image(imem, regs, inits, enable, listing, self.warnings)


def assemble(source: str, filename: str = "<string>", sysclk: float = 50e6,
             defines: dict | None = None) -> Image:
    a = Assembler(filename, sysclk)
    if defines:
        a.defines.update(defines)
        a.cli_defines = set(defines)
    a.parse(source)
    return a.build()


def assemble_file(path: str, sysclk: float = 50e6, defines: dict | None = None) -> Image:
    with open(path) as f:
        return assemble(f.read(), path, sysclk, defines)


def assemble_files(paths, sysclk: float = 50e6, defines: dict | None = None) -> Image:
    """Assemble several source files into one image (programs share IMEM)."""
    a = Assembler(paths[0] if len(paths) == 1 else "+".join(paths), sysclk)
    if defines:
        a.defines.update(defines)
        a.cli_defines = set(defines)
    for path in paths:
        a.file = path
        with open(path) as f:
            a.parse(f.read(), final=False)
    if not a.programs:
        raise AsmError(paths[0], 1, "no .program found")
    return a.build()


def image_dict(img: Image) -> dict:
    d = {"imem": img.imem, "regs": img.regs, "enable_mask": img.enable_mask}
    if img.init:
        d["init"] = img.init
    return d


def main(argv=None):
    ap = argparse.ArgumentParser(description="Vernier assembler")
    ap.add_argument("source", nargs="+")
    ap.add_argument("-o", "--output")
    ap.add_argument("--listing", action="store_true")
    ap.add_argument("--sysclk", type=float, default=50e6)
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE")
    a = ap.parse_args(argv)
    defs = {}
    for d in a.D:
        k, v = d.split("=", 1)
        defs[k] = evaluate(v, {})
    try:
        img = assemble_files(a.source, a.sysclk, defs)
    except AsmError as e:
        print(e, file=sys.stderr)
        return 1
    for w in img.warnings:
        print(w, file=sys.stderr)
    if a.listing:
        print("\n".join(img.listing))
    out = json.dumps(image_dict(img), indent=1)
    if a.output:
        with open(a.output, "w") as f:
            f.write(out + "\n")
    elif not a.listing:
        print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
