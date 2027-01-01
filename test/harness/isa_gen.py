"""Random program generators for the ISA lockstep test (test/test_isa.py).

v1  `iss.programs.random_program` (the original generator; kept so old
    ISA_SEED values still reproduce with ISA_GEN=v1).
v2  Coverage-directed generator (this file). Same program structure as v1
    (four disjoint IMEM blocks, random lane config, random pin activity) plus:

    * Stratified sub-encodings: every opcode draws its sub-encoding (JMP cond,
      WAIT src x pol, IN src, OUT dst, PUSH/PULL flags, the 273 MOV
      dst x op x src combinations, EVT kind, SET dst, ALU fn) from a shuffled
      deck that is only reshuffled when exhausted, so N programs spread over all
      encodings instead of sampling them independently. MOV gets a larger share
      of the opcode mix because its cross has 273 bins.
    * Model in the loop: TRIES candidates are generated for each program and
      run on the ISS with coverage sampling (test/coverage/iss_run.py, with the
      lockstep's SPI timing). The candidate with the best score (4 x coverage
      bins not hit so far + sub-encodings not executed so far) is kept; the
      cards of its slots that were never attempted go back on top of their
      decks, so the next program draws them again.
    * Illegal words: with probability P_ILLEGAL one slot of one lane is an
      illegal encoding (deck over the 8 illegal classes of spec 5).
    * Host activity while the lanes run (`Program.host_writes`): forced
      instructions (legal, PC-writing, always-stalling, illegal, on enabled,
      disabled or halted lanes), RESTART of running lanes with a new START,
      EVT writes (release `evt set wait` / `wait evt`), TX FIFO refills and
      RX FIFO reads (keep autopull/autopush lanes alive; read data is checked).

    The decks are shared by the programs of one run, so program i depends on
    programs 0..i-1 of the same seed. `program_list` regenerates them (ISS
    only, about 0.1 s per program), so ISA_SEED=s ISA_PROGRAM=i still
    reproduces program i alone.
"""

from __future__ import annotations

import copy
import random
import sys
from pathlib import Path

from iss import isa
from iss.config import LaneCfg
from iss.model import (IMEM_DEPTH, Vernier, L_INSTR_HI, L_START, R_CTRL, R_EVT, R_OWNER_HI,
                       R_OWNER_LO, lane_base)
from iss.programs import _RESERVED, Program, random_instr, random_program

# test/coverage holds plain modules (isa_cov, iss_run), not a package: the name
# `coverage` would shadow coverage.py
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "coverage"))

TRIES = 4                # candidates per program (best one is kept)
TAIL, TRIES_TAIL = 5, 12  # more candidates for the last TAIL programs of a run
P_FULL_WRAP = 0.7        # probability that WRAP spans the lane's whole IMEM block
P_TIME_TEMPLATE = 0.15   # per lane: 'mov x, tb; add x, imm; wait time' (X ahead of TB)
P_ILLEGAL = 0.4          # probability that a program contains one illegal IMEM word
HOST_EVENTS = (2, 4)     # host transactions per program while the lanes run
# opcode mix: JMP WAIT IN OUT PUSH/PULL MOV EVT SET ALU
OP_WEIGHTS = [12, 9, 9, 9, 8, 44, 7, 11, 9]


class _Decks:
    def __init__(self, rng: random.Random):
        self.rng = rng
        self.decks: dict = {}

    def draw(self, name: str, items):
        d = self.decks.get(name)
        if not d:
            d = list(items)
            self.rng.shuffle(d)
            self.decks[name] = d
        return d.pop()

    def give_back(self, name: str, card) -> None:
        self.decks.setdefault(name, []).append(card)   # on top: drawn next


_MOV_CROSS = [(d, o, s) for d in range(7) for o in range(3) for s in range(13)]
_WAIT_CROSS = [(s, p) for s in range(5) for p in range(2)]
_PP_CROSS = [(pl, c, b) for pl in range(2) for c in range(2) for b in range(2)]
# illegal words, one builder per class (spec 5: ops 9-15 and the "illegal" encodings)
_ILLEGAL = {
    "op9-15": lambda r: isa.word(r.randint(9, 15), r.randrange(0x800), r.randrange(32)),
    "wait.src5-7": lambda r: isa.word(isa.OP_WAIT, (r.randrange(2) << 10) | (r.randint(5, 7) << 7)
                                      | r.randrange(16), r.randrange(32)),
    "in.src5": lambda r: isa.word(isa.OP_IN, (5 << 8) | r.randrange(32), r.randrange(32)),
    "mov.op3": lambda r: isa.word(isa.OP_MOV, (r.randrange(7) << 8) | (3 << 6) | r.randrange(13),
                                  r.randrange(32)),
    "mov.src13-31": lambda r: isa.word(isa.OP_MOV, (r.randrange(7) << 8) | (r.randrange(3) << 6)
                                       | r.randint(13, 31), r.randrange(32)),
    "mov.dst7": lambda r: isa.word(isa.OP_MOV, (7 << 8) | (r.randrange(3) << 6) | r.randrange(13),
                                   r.randrange(32)),
    "set.dst3/5-7": lambda r: isa.word(isa.OP_SET, (r.choice([3, 5, 6, 7]) << 8) | r.randrange(32),
                                       r.randrange(32)),
    "alu.fn6-7": lambda r: isa.word(isa.OP_ALU, (r.randint(6, 7) << 8) | r.randrange(32),
                                    r.randrange(32)),
}


def _iss_run(p: Program):
    """Run `p` on the ISS (deterministic). Returns (IMEM addresses a lane
    attempted to execute, IsaCoverage of the run)."""
    from isa_cov import IsaCoverage, coverage_iss
    from iss_run import run_iss

    seen = set()
    cov = IsaCoverage("generator")

    class Tracking(coverage_iss(cov)):
        def _execute(self, ln, w, ctx, forced):
            if not forced:
                seen.add(ln.pc)
            return super()._execute(ln, w, ctx, forced)

    run_iss(p, Tracking)
    return seen, cov


class GenV2:
    def __init__(self, seed: int, n: int | None = None):
        """`n`: number of programs in the run (the last TAIL get TRIES_TAIL tries,
        so sub-encodings drawn late are still executed once)."""
        self.seed = seed
        self.n = n
        self.decks = _Decks(random.Random(seed ^ 0xC0FE))
        self.done: set = set()   # (deck, card) executed at least once (ISS run)
        self.bins_hit: set = set()   # coverage bins hit by the kept programs (ISS run)

    # ------------------------------------------------------------- instructions
    def instr(self, rng: random.Random, lo: int, hi: int, used=None) -> int:
        """One legal instruction. `used` (list) receives the (deck, card) drawn."""
        def D(name, items):
            c = self.decks.draw(name, items)
            if used is not None:
                used.append((name, c))
            return c

        def addr():
            return rng.randint(lo, hi) if rng.random() < 0.95 else rng.randrange(IMEM_DEPTH)

        op = rng.choices(range(9), weights=OP_WEIGHTS)[0]
        if op == isa.OP_JMP:
            a = (D("jmp", range(8)) << 8) | addr()
        elif op == isa.OP_WAIT:
            src, pol = D("wait", _WAIT_CROSS)
            idx = rng.randrange(4) if src == 2 and rng.random() < 0.8 else rng.randrange(16)
            a = (pol << 10) | (src << 7) | idx
        elif op == isa.OP_IN:
            a = (D("in", [0, 1, 2, 3, 4, 6, 7]) << 8) | rng.randrange(32)
        elif op == isa.OP_OUT:
            a = (D("out", range(8)) << 8) | rng.randrange(32)
        elif op == isa.OP_PUSHPULL:
            pl, c, b = D("pp", _PP_CROSS)
            a = (pl << 10) | (c << 9) | (b << 8)
        elif op == isa.OP_MOV:
            d, o, s = D("mov", _MOV_CROSS)
            a = (d << 8) | (o << 6) | s
        elif op == isa.OP_EVT:
            clr, wt = D("evt", [(0, 0), (0, 1), (1, 0), (1, 1)])
            a = (clr << 10) | (wt << 9) | rng.randrange(4 if rng.random() < 0.8 else 8)
        elif op == isa.OP_SET:
            a = (D("set", [0, 1, 2, 4]) << 8) | rng.randrange(32)
        else:
            a = (D("alu", range(6)) << 8) | rng.randrange(32)
        if rng.random() < 0.1:
            a |= rng.randrange(0x800) & _RESERVED[op]
        sd = rng.randrange(32) if rng.random() < 0.25 else rng.randrange(4)
        w = isa.word(op, a, sd)
        assert not isa.is_illegal(w)
        return w

    def illegal(self, rng: random.Random, used=None) -> int:
        cls = self.decks.draw("illegal", sorted(_ILLEGAL))
        if used is not None:
            used.append(("illegal", cls))
        w = _ILLEGAL[cls](rng)
        assert isa.is_illegal(w)
        return w

    # ------------------------------------------------------------- host activity
    def forced_word(self, rng: random.Random, lo: int, hi: int) -> int:
        kind = self.decks.draw("forced", ["legal", "legal", "jmp", "stall", "illegal", "evtwait"])
        if kind == "legal":
            # v1 instruction generator: forced words do not draw from the decks
            # (a forced word may never run, e.g. when the run ends first)
            return random_instr(rng, lo, hi)
        if kind == "jmp":
            return isa.jmp(rng.randint(lo, hi), rng.choice(isa.JMP_CONDS), sd=rng.randrange(32))
        if kind == "stall":
            # no TDC events in the lockstep: 'wait 1 tdc' always stalls -> discarded (5.9)
            return isa.wait(1, "tdc", rng.randrange(2), sd=rng.randrange(32))
        if kind == "evtwait":
            return isa.evt("set", rng.randrange(4), wait_=True, sd=rng.randrange(32))
        return self.illegal(rng)

    def host_events(self, rng: random.Random, p: Program, blocks, cycles: int) -> list:
        ev = []
        n = rng.randint(*HOST_EVENTS)
        # spread over the run; each transaction takes ~300-700 clk of SPI time
        times = sorted(rng.randrange(50, max(51, cycles - 400)) for _ in range(n))
        for t in times:
            kind = self.decks.draw("host", ["forced", "forced", "restart", "evt", "txf", "rxf"])
            lane = rng.randrange(4)
            lo, hi = blocks[lane]
            if kind == "forced":
                off = [k for k in range(4) if not (p.mask >> k) & 1]
                if off and rng.random() < 0.5:     # forced on a disabled lane (5.9)
                    lane = rng.choice(off)
                    lo, hi = blocks[lane]
                w = self.forced_word(rng, lo, hi)
                ev.append((t, lane_base(lane) + L_INSTR_HI, [(w >> 16) & 15, w & 0xFFFF]))
            elif kind == "restart":
                if rng.random() < 0.5:   # new START inside the block first
                    ev.append((t, lane_base(lane) + L_START, [rng.randint(lo, hi)]))
                sub = (rng.randrange(1, 16) & p.mask) or (1 << lane)
                ev.append((t, R_CTRL, [p.mask | (sub << 4)]))
            elif kind == "evt":
                ev.append((t, R_EVT, [rng.randrange(256)]))
            elif kind == "txf":
                ev.append((t, ("txf", lane), [rng.randrange(65536) for _ in range(rng.randint(1, 4))]))
            else:
                ev.append((t, ("rxf", lane), rng.randint(1, 4)))
        return ev

    # ------------------------------------------------------------- program
    def program(self, index: int, cycles: int = 2000) -> Program:
        start = copy.deepcopy(self.decks.decks)
        best = None
        tail = self.n is not None and index >= self.n - TAIL
        for t in range(TRIES_TAIL if tail else TRIES):
            self.decks.decks = copy.deepcopy(start)
            p, cards = self._build(index, t, cycles)
            seen, cov = _iss_run(p)
            new_cards = {c for a in seen if a in cards for c in cards[a]} - self.done
            new_bins = {k for k, n in cov.hits.items() if n} - self.bins_hit
            score = 4 * len(new_bins) + len(new_cards)
            if best is None or score > best[0]:
                best = (score, p, cards, seen, self.decks.decks, new_bins)
        _, p, cards, seen, self.decks.decks, new_bins = best
        self.bins_hit |= new_bins
        for a in sorted(cards, reverse=True):
            if a in seen:
                self.done.update(cards[a])
            else:
                self._give_back(cards[a])
        return p

    def _build(self, index: int, attempt: int, cycles: int):
        seed = self.seed * 1000 + index
        rng = random.Random(seed ^ 0x2B2B ^ (attempt * 0x9E3779B1))
        p = Program(f"random_v2_{seed}", cycles=cycles, input_seed=seed ^ 0x5A5A,
                    input_activity=rng.choice([0.02, 0.1, 0.3]),
                    ext_activity=rng.choice([0.0, 0.02, 0.1]))
        mask = 15 if rng.random() < 0.75 else rng.randrange(1, 16)
        cuts = sorted(rng.randint(0, IMEM_DEPTH - 12) for _ in range(3))
        lengths = [a - b + 3 for a, b in zip(cuts + [IMEM_DEPTH - 12], [0] + cuts)]
        bases = [sum(lengths[:n]) for n in range(4)]
        blocks = [(bases[n], bases[n] + lengths[n] - 1) for n in range(4)]
        cards: dict = {}
        for n in range(4):
            base, length = bases[n], lengths[n]
            for i in range(length):
                used = cards[base + i] = []
                p.imem[base + i] = self.instr(rng, base, base + length - 1, used)
            cfg = LaneCfg(
                clkdiv_int=rng.choices([1, 2, 3, 5], weights=[8, 2, 1, 1])[0],
                clkdiv_frac=rng.randrange(256) if rng.random() < 0.3 else 0,
                jmp_pin=rng.randrange(16),
                autopush=rng.random() < 0.3, autopull=rng.random() < 0.3,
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
            if rng.random() < P_FULL_WRAP:   # whole block reachable without jumps
                cfg.wrap_bottom, cfg.wrap_top = base, base + length - 1
            if rng.random() < 0.2:
                cfg.wrap_top |= 32
            if rng.random() < 0.2:
                cfg.wrap_bottom |= 32
            if length >= 3 and rng.random() < P_TIME_TEMPLATE:
                # constrained template: X = TB + imm, so the WAIT time stalls first
                a = base + rng.randrange(length - 2)
                for k, line in enumerate(["mov x, tb", f"add x, {rng.randint(8, 31)}",
                                          f"wait {rng.randrange(2)} time 0"]):
                    p.imem[a + k] = isa.asm(line)
                    self._give_back(cards.pop(a + k, ()))
            p.lanes[n] = cfg
            p.tx[n] = [rng.randrange(65536) for _ in range(rng.randint(0, 4))]
        if rng.random() < P_ILLEGAL:
            n = rng.randrange(4)
            lo, hi = blocks[n]
            a = rng.randint(lo, hi)
            self._give_back(cards.pop(a, ()))
            used = cards[a] = []
            p.imem[a] = self.illegal(rng, used)
        p.en_mask = mask
        p.globals_ = {R_OWNER_LO: rng.randrange(65536), R_OWNER_HI: rng.randrange(65536),
                      R_EVT: rng.randrange(256)}
        p.host_writes = self.host_events(rng, p, blocks, cycles)
        p.seed_info = f"seed={seed} try={attempt}"
        return p, cards

    def _give_back(self, used) -> None:
        """Put drawn cards back on top of their decks (drawn next)."""
        for name, card in used:
            self.decks.give_back(name, card)


def program_list(gen: str, seed: int, n: int, cycles: int, upto=None) -> list:
    """Programs 0..n-1 (or 0..upto) of a random run, in order."""
    last = n if upto is None else upto + 1
    if gen == "v1":
        return [random_program(seed * 1000 + i, cycles) for i in range(last)]
    if gen == "v2":
        g = GenV2(seed, n)
        return [g.program(i, cycles) for i in range(last)]
    raise ValueError(f"unknown generator {gen!r} (v1, v2)")
