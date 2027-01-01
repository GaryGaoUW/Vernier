"""Cycle-accurate golden model (ISS) of the Vernier lane subsystem.

Written from docs/spec.md (v1.1, updated for v1.5: 32-word IMEM, no host IMEM read) only (§1, §3, §4, §5, plus the lane-visible parts of
§6/§7). It does NOT model the SPI host port bit stream, the TDC delay line or the
FDLY chain; see the docstring of `Vernier` for what is modelled and the timing
contract.

Points where the spec does not pin behaviour down are marked `# SPEC-AMBIGUITY:`.
"""

from __future__ import annotations

import copy
from collections import deque
from dataclasses import dataclass, field

from . import isa

M16 = 0xFFFF
IMEM_DEPTH = 32
PC_MASK = IMEM_DEPTH - 1   # 5-bit PC (spec v1.5)
NLANES = 4
FIFO_DEPTH = 4
NTDC = 2

# Global register addresses (§3.1)
R_ID, R_CTRL, R_FSTAT, R_FLAGS, R_OWNER_LO, R_OWNER_HI, R_EVT, R_TB, R_FDLY, R_RO = range(10)
ID_VALUE = 0x5601
# Lane register offsets (§3.2)
L_CLKDIV_INT, L_CLKDIV_FRAC, L_EXECCTRL, L_SHIFTCTRL, L_PINCTRL0, L_PINCTRL1, L_START, \
    L_PC, L_INSTR_HI, L_INSTR_LO, L_X, L_Y = range(12)
# TDC register offsets (§3.3)
T_TCTRL, T_WINDOW, T_EVCOUNT, T_GLCOUNT, T_LAST_C, T_LAST_F = range(6)

_LANE_RW_MASK = {L_CLKDIV_INT: 0xFFFF, L_CLKDIV_FRAC: 0x00FF, L_EXECCTRL: 0xFFFF,
                 L_SHIFTCTRL: 0xFFFF, L_PINCTRL0: 0xFFFF, L_PINCTRL1: 0x07FF,
                 L_START: PC_MASK, L_INSTR_HI: 0x000F}
_LANE_RESET = {L_CLKDIV_INT: 1, L_CLKDIV_FRAC: 0, L_EXECCTRL: 31, L_SHIFTCTRL: 0,
               L_PINCTRL0: 0, L_PINCTRL1: 0, L_START: 0, L_INSTR_HI: 0}


def lane_base(n: int) -> int:
    return 0x10 + 0x10 * n


def tdc_base(c: int) -> int:
    return 0x50 + 0x08 * c


def bitrev16(v: int) -> int:
    return int(f"{v & M16:016b}"[::-1], 2)


def _mask(n: int) -> int:
    return (1 << n) - 1


def group(base: int, count: int, value: int) -> tuple[int, int]:
    """Pin group of `count` pins from `base` (mod 16): returns (pinmask, pinvalue)."""
    m = v = 0
    for i in range(count):
        p = (base + i) & 15
        m |= 1 << p
        if (value >> i) & 1:
            v |= 1 << p
    return m, v


def _thr(v: int) -> int:
    return v if 1 <= v <= 16 else 16


@dataclass
class _Outcome:
    kind: str = "done"            # done | stall | halt
    regs: dict = field(default_factory=dict)   # lane attribute -> new value
    pc: int | None = None
    pin_out: tuple | None = None  # (mask, value)
    pin_dir: tuple | None = None
    tx_pop: bool = False
    rx_push: int | None = None
    evt_set: list = field(default_factory=list)
    evt_clr: list = field(default_factory=list)
    tdc_pop: list = field(default_factory=list)
    fdly: int | None = None
    # effects that happen although the instruction stalls (EVT set+wait first tick)
    stall_evt_set: list = field(default_factory=list)
    set_evt_pending: bool = False


@dataclass
class _Ctx:
    """Start-of-cycle snapshot of state shared between lanes."""
    pins: int
    tb: int
    evt: int
    tdc_valid: list
    tdc_word: list
    tdc_coarse: list
    tdc_owner: list


class Lane:
    def __init__(self, n: int):
        self.n = n
        self.regs = dict(_LANE_RESET)
        self.pc = 0
        self.x = self.y = 0
        self.isr = self.osr = 0
        self.isr_cnt = 0
        self.osr_cnt = 16
        self.delay = 0
        self.div_acc = 0
        self.pin_out = 0
        self.pin_dir = 0
        self.halted = False
        self.stalled = False
        # Hidden state needed by "evt set wait" (set happens once, on the first tick).
        # SPEC-AMBIGUITY: spec §4.1 lists no such state; we clear it on completion,
        # on RESTART and when a forced instruction writes the PC.
        self.evt_wait_pending = False
        self.tx: deque = deque()
        self.rx: deque = deque()
        self.forced_now: int | None = None   # forced instruction executing this cycle
        self.forced_next: int | None = None  # written by host at this edge
        self.last = None    # debug: (pc, word, kind) of the last execution attempt
        self.ticks = 0      # statistics: divider ticks
        self.executed = 0   # statistics: completed (non-stalled) instructions

    # ---- decoded config ----
    @property
    def div(self) -> int:
        i = self.regs[L_CLKDIV_INT] or 65536
        # SPEC-AMBIGUITY: "INT = 0 -> 65536*256": we read it as INT_eff = 65536 and still
        # add FRAC (DIV = 65536*256 + FRAC), consistent with "CLKDIV_INT 0 means 65536".
        return i * 256 + self.regs[L_CLKDIV_FRAC]

    # WRAP fields are 6 bits wide in EXECCTRL (read back raw); only the low 5 are used.
    wrap_top = property(lambda s: s.regs[L_EXECCTRL] & PC_MASK)
    wrap_bottom = property(lambda s: (s.regs[L_EXECCTRL] >> 6) & PC_MASK)
    jmp_pin = property(lambda s: (s.regs[L_EXECCTRL] >> 12) & 15)
    autopush = property(lambda s: bool(s.regs[L_SHIFTCTRL] & 1))
    autopull = property(lambda s: bool((s.regs[L_SHIFTCTRL] >> 1) & 1))
    in_shr = property(lambda s: bool((s.regs[L_SHIFTCTRL] >> 2) & 1))
    out_shr = property(lambda s: bool((s.regs[L_SHIFTCTRL] >> 3) & 1))
    push_thr = property(lambda s: _thr((s.regs[L_SHIFTCTRL] >> 4) & 31))
    pull_thr = property(lambda s: _thr((s.regs[L_SHIFTCTRL] >> 9) & 31))
    side_en = property(lambda s: bool((s.regs[L_SHIFTCTRL] >> 14) & 1))
    side_pindir = property(lambda s: bool((s.regs[L_SHIFTCTRL] >> 15) & 1))
    out_base = property(lambda s: s.regs[L_PINCTRL0] & 15)
    out_count = property(lambda s: min(16, (s.regs[L_PINCTRL0] >> 4) & 31))
    set_base = property(lambda s: (s.regs[L_PINCTRL0] >> 9) & 15)
    set_count = property(lambda s: min(5, (s.regs[L_PINCTRL0] >> 13) & 7))
    in_base = property(lambda s: s.regs[L_PINCTRL1] & 15)
    side_base = property(lambda s: (s.regs[L_PINCTRL1] >> 4) & 15)
    side_count = property(lambda s: min(5, (s.regs[L_PINCTRL1] >> 8) & 7))

    def in_pins(self, pins: int) -> int:
        b = self.in_base
        return ((pins >> b) | (pins << (16 - b))) & M16 if b else pins & M16

    def pc_reg(self) -> int:
        return self.pc | (int(self.stalled) << 8) | (int(self.halted) << 9)

    def restart(self):
        self.pc = self.regs[L_START]
        self.isr_cnt = 0
        self.isr = 0
        self.osr_cnt = 16
        self.osr = 0
        self.delay = 0
        self.div_acc = 0
        self.halted = False
        # SPEC-AMBIGUITY: RESTART does not list PC.stalled; we clear it (no instruction
        # has been attempted since the restart).
        self.stalled = False
        self.evt_wait_pending = False
        # SPEC-AMBIGUITY: §5.8 "Cleared by RESTART" is read as clearing the lane's
        # `halted` only (the explicit §4.3 list); FLAGS.HALT[n] stays set until W1C.

    def side_set(self, w: int):
        """-> ((mask, value) or None, delay)."""
        S = self.side_count
        f = (w >> 11) & 31
        if S == 0:
            return None, f
        side = f >> (5 - S)
        delay = f & _mask(5 - S)
        if self.side_en:
            if not (side >> (S - 1)) & 1:
                return None, delay
            nb, data = S - 1, side & _mask(S - 1)
        else:
            nb, data = S, side
        if nb == 0:
            return None, delay
        return group(self.side_base, nb, data), delay


class Vernier:
    """Golden model, one `step()` per rising `clk` edge.

    Timing contract
    ---------------
    * `step(inputs)` models one rising edge. `inputs` = pin levels present at that edge
      (`ui_in`, `uio_in` = resolved uio bus). They enter sync stage 1 at this edge; a
      lane instruction uses sync stage 2 (value captured at the previous edge), so a pin
      change set up before edge k is first used by an instruction executing at edge k+2.
    * `outputs` after `step()` are the pin levels after that edge (owner mux is
      combinational from the lanes' pin_out/pin_dir flops). uo_out[7] (MISO) is always
      reported as 0 here and must not be compared.
    * Host methods (`write_reg`, `write_imem`, `txf_push`, `rxf_pop`, `inject_tdc_event`)
      are queued and take effect AT THE NEXT `step()` edge, after all lane operations of
      that cycle (host wins). `read_reg` returns current state immediately. There is
      no host IMEM read (READ_IMEM removed in v1.5); `imem` is inspectable directly.
      A forced instruction (INSTR_LO write committed at edge e) executes at edge e+1.
    * In the cocotb lockstep test the DUT's SPI-to-commit latency K is calibrated once;
      the ISS write is queued for the edge `K` cycles after the edge that samples the
      SCK rising edge of the last bit of the word (see test/test_isa.py).
    """

    def __init__(self):
        self.imem = [0] * IMEM_DEPTH
        self.lanes = [Lane(n) for n in range(NLANES)]
        self.en = 0
        self.flags = 0
        self.owner_lo = 0
        self.owner_hi = 0
        self.evt = 0
        self.tb = 0
        self.fdly = 0
        self.ro = 0
        self.sync1 = 0
        self.sync2 = 0
        self.tdc = [dict(tctrl=0x0700, window=383, evcount=0, glcount=0, last_c=0,
                         last_f=0, valid=False, word=0, coarse=0) for _ in range(NTDC)]
        self.cycle = 0
        self._host_q: list = []
        self._tdc_q: list = []
        self.outputs = self._outputs()

    def clone(self) -> "Vernier":
        return copy.deepcopy(self)

    # ------------------------------------------------------------------ host API
    def write_reg(self, addr: int, value: int):
        self._host_q.append(("reg", addr & 0xFF, value & M16))

    def write_imem(self, addr: int, word: int):
        # bits [23:20] of the 3-byte word are ignored (§2)
        self._host_q.append(("imem", addr % IMEM_DEPTH, word & 0xFFFFF))

    def txf_push(self, lane: int, word: int):
        self._host_q.append(("txf", lane & 3, word & M16))

    def rxf_pop(self, lane: int) -> int:
        """Returns the word the host gets; the pop itself happens at the next edge."""
        rx = self.lanes[lane & 3].rx
        npending = sum(1 for q in self._host_q if q[0] == "rxf" and q[1] == (lane & 3))
        ok = npending < len(rx)
        # decision taken now (state the host port sees); a lane push in the same
        # cycle cannot satisfy this pop.
        self._host_q.append(("rxf", lane & 3, ok))
        return rx[npending] if ok else 0

    def force_instr(self, lane: int, word20: int):
        """Convenience: INSTR_HI then INSTR_LO in the same commit edge."""
        self.write_reg(lane_base(lane) + L_INSTR_HI, (word20 >> 16) & 15)
        self.write_reg(lane_base(lane) + L_INSTR_LO, word20 & M16)

    def inject_tdc_event(self, c: int, coarse: int, fine_word: int):
        """Model a TDC event detected at the next edge (post RISE/FALL/GLITCH filter)."""
        self._tdc_q.append((c & 1, coarse & M16, (fine_word | 0x8000) & M16))

    def read_reg(self, addr: int) -> int:
        addr &= 0xFF
        if addr == R_ID:
            return ID_VALUE
        if addr == R_CTRL:
            return self.en
        if addr == R_FSTAT:
            return self.fstat()
        if addr == R_FLAGS:
            return self.flags
        if addr == R_OWNER_LO:
            return self.owner_lo
        if addr == R_OWNER_HI:
            return self.owner_hi
        if addr == R_EVT:
            return self.evt
        if addr == R_TB:
            return self.tb
        if addr == R_FDLY:
            return self.fdly
        if addr == R_RO:
            return self.ro
        if 0x10 <= addr < 0x50:
            ln = self.lanes[(addr - 0x10) >> 4]
            off = addr & 15
            if off in _LANE_RW_MASK:
                return ln.regs[off]
            if off == L_PC:
                return ln.pc_reg()
            if off == L_X:
                return ln.x
            if off == L_Y:
                return ln.y
            return 0
        if 0x50 <= addr < 0x60:
            t = self.tdc[(addr - 0x50) >> 3]
            off = addr & 7
            return {T_TCTRL: t["tctrl"], T_WINDOW: t["window"], T_EVCOUNT: t["evcount"],
                    T_GLCOUNT: t["glcount"], T_LAST_C: t["last_c"],
                    T_LAST_F: t["last_f"]}.get(off, 0)
        return 0

    def fstat(self) -> int:
        v = 0
        for n, ln in enumerate(self.lanes):
            v |= int(len(ln.rx) > 0) << n
            v |= int(len(ln.rx) >= FIFO_DEPTH) << (4 + n)
            v |= int(len(ln.tx) == 0) << (8 + n)
            v |= int(len(ln.tx) >= FIFO_DEPTH) << (12 + n)
        return v

    # ------------------------------------------------------------------ outputs
    def owner(self, p: int) -> int:
        return ((self.owner_lo >> (2 * p)) & 3) if p < 8 else ((self.owner_hi >> (2 * (p - 8))) & 3)

    def _outputs(self) -> dict:
        uo = uio = oe = 0
        for p in range(7):
            uo |= ((self.lanes[self.owner(p)].pin_out >> p) & 1) << p
        for k in range(8):
            ln = self.lanes[self.owner(8 + k)]
            uio |= ((ln.pin_out >> (8 + k)) & 1) << k
            oe |= ((ln.pin_dir >> (8 + k)) & 1) << k
        # FDLY.EN only delays uo_out[6] in analog time; the logic value is the same.
        return {"uo_out": uo, "uio_out": uio, "uio_oe": oe}

    # ------------------------------------------------------------------ execution
    def _execute(self, ln: Lane, w: int, ctx: _Ctx, forced: bool) -> _Outcome:
        o = _Outcome()
        op = (w >> 16) & 15
        a = w & 0x7FF
        r = o.regs

        def stall():
            o.kind = "stall"
            return o

        def halt():
            o.kind = "halt"
            return o

        if op == isa.OP_JMP:
            cond = (a >> 8) & 7
            x, y = ln.x, ln.y
            if cond == 0:
                taken = True
            elif cond == 1:
                taken = x == 0
            elif cond == 2:
                taken = x != 0
                r["x"] = (x - 1) & M16
            elif cond == 3:
                taken = y == 0
            elif cond == 4:
                taken = y != 0
                r["y"] = (y - 1) & M16
            elif cond == 5:
                taken = x != y
            elif cond == 6:
                taken = bool((ctx.pins >> ln.jmp_pin) & 1)
            else:
                taken = ln.osr_cnt < ln.pull_thr
            if taken:
                o.pc = a & PC_MASK  # bit 5 reserved, ignored
            return o

        if op == isa.OP_WAIT:
            pol = (a >> 10) & 1
            src = (a >> 7) & 7
            idx = a & 15
            if src == 0:
                ok = ((ctx.pins >> idx) & 1) == pol
            elif src == 1:
                ok = ((ctx.pins >> ((ln.in_base + idx) & 15)) & 1) == pol
            elif src == 2:
                e = idx & 7
                ok = ((ctx.evt >> e) & 1) == pol
                if ok and pol:
                    # SPEC-AMBIGUITY: treated as a lane "clear" in the §5.7 ordering
                    # (all clears, then all sets).
                    o.evt_clr.append(e)
            elif src == 3:
                ok = int(ctx.tdc_valid[idx & 1]) == pol
            elif src == 4:
                ok = ((ctx.tb - ln.x) & M16) < 0x8000
            else:
                return halt()
            return o if ok else stall()

        if op == isa.OP_IN:
            src = (a >> 8) & 7
            n = isa.nbits(a & 31)
            if src == 5:
                return halt()
            v = [ln.in_pins(ctx.pins), ln.x, ln.y, 0, ctx.tb, 0, ln.isr, ln.osr][src]
            d = v & _mask(n)
            if ln.in_shr:
                isr = ((ln.isr >> n) | (d << (16 - n))) & M16
            else:
                isr = ((ln.isr << n) | d) & M16
            cnt = min(16, ln.isr_cnt + n)
            if ln.autopush and cnt >= ln.push_thr:
                if len(ln.rx) >= FIFO_DEPTH:
                    return stall()
                o.rx_push = isr
                isr = cnt = 0
            r["isr"], r["isr_cnt"] = isr, cnt
            return o

        if op == isa.OP_OUT:
            dst = (a >> 8) & 7
            n = isa.nbits(a & 31)
            osr, cnt = ln.osr, ln.osr_cnt
            if ln.autopull and cnt >= ln.pull_thr:
                if not ln.tx:
                    return stall()
                o.tx_pop = True
                osr, cnt = ln.tx[0], 0
            if ln.out_shr:
                d = osr & _mask(n)
                osr = osr >> n
            else:
                d = (osr >> (16 - n)) & _mask(n)
                osr = (osr << n) & M16
            r["osr"], r["osr_cnt"] = osr, min(16, cnt + n)
            if dst == 0:
                o.pin_out = group(ln.out_base, min(n, ln.out_count), d)
            elif dst == 1:
                r["x"] = d
            elif dst == 2:
                r["y"] = d
            elif dst == 4:
                # SPEC-AMBIGUITY: PINDIRS uses the same min(n, OUT_COUNT) pin count as PINS.
                o.pin_dir = group(ln.out_base, min(n, ln.out_count), d)
            elif dst == 5:
                o.pc = d & PC_MASK
            elif dst == 6:
                r["isr"], r["isr_cnt"] = d, n
            elif dst == 7:
                o.fdly = d & 0x1FF
            return o

        if op == isa.OP_PUSHPULL:
            is_pull = (a >> 10) & 1
            cond = (a >> 9) & 1
            block = (a >> 8) & 1
            if not is_pull:
                if cond and ln.isr_cnt < ln.push_thr:
                    return o
                if len(ln.rx) >= FIFO_DEPTH:
                    if block:
                        return stall()
                else:
                    o.rx_push = ln.isr
                r["isr"], r["isr_cnt"] = 0, 0
            else:
                if cond and ln.osr_cnt < ln.pull_thr:
                    return o
                if not ln.tx:
                    if block:
                        return stall()
                    r["osr"] = ln.x
                else:
                    o.tx_pop = True
                    r["osr"] = ln.tx[0]
                r["osr_cnt"] = 0
            return o

        if op == isa.OP_MOV:
            dst = (a >> 8) & 7
            mop = (a >> 6) & 3
            src = a & 31
            if mop == 3 or src >= 13 or dst == 7:
                return halt()
            if src == 0:
                v = ln.in_pins(ctx.pins)
            elif src == 1:
                v = ln.x
            elif src == 2:
                v = ln.y
            elif src == 3:
                v = 0
            elif src == 4:
                v = int(len(ln.tx) > 0) | (int(len(ln.rx) < FIFO_DEPTH) << 1)
            elif src == 5:
                v = ln.isr
            elif src == 6:
                v = ln.osr
            elif src == 7:
                v = ctx.tb
            elif src in (8, 10):
                v = ctx.tdc_coarse[(src - 8) >> 1]
            elif src in (9, 11):
                c = (src - 9) >> 1
                # spec 12: "the TDCF read returns 0 while not valid"
                # (RTL src/vn_tdc.v: fine_word = valid ? fine_q : 0)
                v = ctx.tdc_word[c] if ctx.tdc_valid[c] else 0
                if ctx.tdc_owner[c] == ln.n:
                    o.tdc_pop.append(c)
            else:
                v = ctx.evt
            if mop == 1:
                v = ~v & M16
            elif mop == 2:
                v = bitrev16(v)
            if dst == 0:
                o.pin_out = group(ln.out_base, ln.out_count, v)
            elif dst == 1:
                r["x"] = v
            elif dst == 2:
                r["y"] = v
            elif dst == 3:
                o.fdly = v & 0x1FF
            elif dst == 4:
                o.pc = v & PC_MASK
            elif dst == 5:
                r["isr"], r["isr_cnt"] = v, 0
            else:
                r["osr"], r["osr_cnt"] = v, 0
            return o

        if op == isa.OP_EVT:
            clr = (a >> 10) & 1
            wt = (a >> 9) & 1
            idx = a & 7
            if clr:
                o.evt_clr.append(idx)
                return o
            if not wt:
                o.evt_set.append(idx)
                return o
            if forced:
                # SPEC-AMBIGUITY: a forced "evt set wait" always stalls after setting, so
                # it "would stall" -> discarded entirely (no set).
                return stall()
            if not ln.evt_wait_pending:
                o.stall_evt_set.append(idx)
                o.set_evt_pending = True
                return stall()
            if (ctx.evt >> idx) & 1:
                return stall()
            r["evt_wait_pending"] = False
            return o

        if op == isa.OP_SET:
            dst = (a >> 8) & 7
            imm = a & 31
            if dst == 0:
                o.pin_out = group(ln.set_base, ln.set_count, imm)
            elif dst == 1:
                r["x"] = imm
            elif dst == 2:
                r["y"] = imm
            elif dst == 4:
                o.pin_dir = group(ln.set_base, ln.set_count, imm)
            else:
                return halt()
            return o

        if op == isa.OP_ALU:
            fn = (a >> 8) & 7
            imm = a & 31
            if fn == 0:
                r["x"] = (ln.x + ln.y) & M16
            elif fn == 1:
                r["x"] = (ln.x - ln.y) & M16
            elif fn == 2:
                r["x"] = (ln.x + imm) & M16
            elif fn == 3:
                r["x"] = (ln.x - imm) & M16
            elif fn == 4:
                r["y"] = (ln.y + imm) & M16
            elif fn == 5:
                r["y"] = (ln.y - imm) & M16
            else:
                return halt()
            return o

        return halt()  # ops 9..15

    @staticmethod
    def _apply_pins(ln: Lane, o: _Outcome, side):
        if o.pin_out:
            m, v = o.pin_out
            ln.pin_out = (ln.pin_out & ~m) | v
        if o.pin_dir:
            m, v = o.pin_dir
            ln.pin_dir = (ln.pin_dir & ~m) | v
        if side:  # side-set wins over the instruction (§4.5)
            m, v = side
            if ln.side_pindir:
                ln.pin_dir = (ln.pin_dir & ~m) | v
            else:
                ln.pin_out = (ln.pin_out & ~m) | v

    def _commit(self, ln: Lane, o: _Outcome, side, g: dict):
        for k, v in o.regs.items():
            setattr(ln, k, v)
        if o.tx_pop:
            ln.tx.popleft()
        if o.rx_push is not None:
            ln.rx.append(o.rx_push)
        self._apply_pins(ln, o, side)
        g["clr"] += o.evt_clr
        g["set"] += o.evt_set
        g["pop"] += o.tdc_pop
        if o.fdly is not None and g["fdly"] is None:
            g["fdly"] = o.fdly  # §7: lowest-numbered lane wins (lanes iterate 0..3)

    def _halt(self, ln: Lane):
        # §5.8: illegal -> halted, FLAGS.HALT[n], no effects.
        # SPEC-AMBIGUITY: "no effects" taken to include side-set; PC unchanged.
        ln.halted = True
        self.flags |= 1 << (8 + ln.n)

    def step(self, inputs: dict | None = None) -> dict:
        inputs = inputs or {}
        ui = inputs.get("ui_in", 0) & 0xFF
        uio = inputs.get("uio_in", 0) & 0xFF
        ctx = _Ctx(pins=self.sync2, tb=self.tb, evt=self.evt,
                   tdc_valid=[t["valid"] for t in self.tdc],
                   tdc_word=[t["word"] for t in self.tdc],
                   tdc_coarse=[t["coarse"] for t in self.tdc],
                   tdc_owner=[(t["tctrl"] >> 5) & 3 for t in self.tdc])
        tx_len0 = [len(ln.tx) for ln in self.lanes]
        g = {"clr": [], "set": [], "pop": [], "fdly": None}
        # §4.3 (v1.2): RESTART at this edge suppresses all execution of that lane in
        # this cycle, including a forced instruction (which is discarded).
        restart_mask = 0
        for q in self._host_q:
            if q[0] == "reg" and q[1] == R_CTRL:
                restart_mask |= (q[2] >> 4) & 15

        for ln in self.lanes:
            forced = ln.forced_now
            ln.forced_now = None
            if (restart_mask >> ln.n) & 1:
                continue
            tick = False
            if (self.en >> ln.n) & 1:
                ln.div_acc += 256
                if ln.div_acc >= ln.div:
                    ln.div_acc -= ln.div
                    tick = True
                    ln.ticks += 1
            if forced is not None:
                # §5.9 v1.1: normal execution suppressed, the tick (if any) is lost.
                o = self._execute(ln, forced, ctx, forced=True)
                ln.last = ("forced", forced, o.kind)
                if o.kind == "halt":
                    self._halt(ln)
                elif o.kind == "done":
                    side, _ = ln.side_set(forced)
                    self._commit(ln, o, side, g)
                    if o.pc is not None:
                        ln.pc = o.pc
                        ln.evt_wait_pending = False
                continue
            if not tick or ln.halted:
                continue
            if ln.delay > 0:
                ln.delay -= 1
                continue
            w = self.imem[ln.pc]
            o = self._execute(ln, w, ctx, forced=False)
            ln.last = (ln.pc, w, o.kind)
            if o.kind == "halt":
                self._halt(ln)
                continue
            side, delay = ln.side_set(w)
            if o.kind == "stall":
                ln.stalled = True
                self._apply_pins(ln, _Outcome(), side)
                g["set"] += o.stall_evt_set
                if o.set_evt_pending:
                    ln.evt_wait_pending = True
                continue
            ln.stalled = False
            ln.executed += 1
            self._commit(ln, o, side, g)
            ln.delay = delay
            if o.pc is not None:
                ln.pc = o.pc
                ln.evt_wait_pending = False  # spec 12: a PC write clears the set-wait bit
            elif ln.pc == ln.wrap_top:
                ln.pc = ln.wrap_bottom
            else:
                ln.pc = (ln.pc + 1) % IMEM_DEPTH

        # ---- shared state updates from lanes (§5.7: clears, then sets)
        for e in g["clr"]:
            self.evt &= ~(1 << e)
        for e in g["set"]:
            self.evt |= 1 << e
        for c in g["pop"]:
            self.tdc[c]["valid"] = False
            # spec 12: pop clears only `valid`; TDCC and the stored fine bits keep
            # their value, but a TDCF read returns 0 while not valid (MOV above).
            self.tdc[c]["word"] &= 0x7FFF
        if g["fdly"] is not None:
            self.fdly = (self.fdly & ~0x1FF) | g["fdly"]

        # ---- TDC events (injected)
        for c, coarse, word in self._tdc_q:
            t = self.tdc[c]
            if (t["tctrl"] >> 7) & 1:  # FREEZE: no events
                continue
            t["evcount"] = (t["evcount"] + 1) & M16
            if (word >> 13) & 1:
                t["glcount"] = (t["glcount"] + 1) & M16
            t["last_c"], t["last_f"] = coarse, word
            # SPEC-AMBIGUITY: "new event while valid" uses valid at the start of the
            # cycle, so an event arriving in the cycle of a pop is still dropped.
            if ctx.tdc_valid[c]:
                self.flags |= 1 << (12 + c)
            else:
                t["valid"], t["word"], t["coarse"] = True, word, coarse
        self._tdc_q = []

        self.tb = (self.tb + 1) & M16

        # ---- host operations (after lane ops: host wins)
        for q in self._host_q:
            kind = q[0]
            if kind == "reg":
                self._host_write(q[1], q[2])
            elif kind == "imem":
                self.imem[q[1]] = q[2]
            elif kind == "txf":
                ln = self.lanes[q[1]]
                # SPEC-AMBIGUITY: "full" judged at the start of the cycle.
                if tx_len0[q[1]] >= FIFO_DEPTH or len(ln.tx) >= FIFO_DEPTH:
                    self.flags |= 1 << q[1]
                else:
                    ln.tx.append(q[2])
            elif kind == "rxf":
                ln = self.lanes[q[1]]
                if q[2]:
                    ln.rx.popleft()
                else:
                    self.flags |= 1 << (4 + q[1])
        self._host_q = []

        self.sync2 = self.sync1
        self.sync1 = ui | (uio << 8)
        for ln in self.lanes:
            ln.forced_now, ln.forced_next = ln.forced_next, None
        self.cycle += 1
        self.outputs = self._outputs()
        return self.outputs

    def _host_write(self, addr: int, v: int):
        if addr == R_CTRL:
            self.en = v & 15
            for n, ln in enumerate(self.lanes):
                if (v >> (4 + n)) & 1:
                    ln.restart()
                if (v >> (8 + n)) & 1:
                    ln.tx.clear()
                    ln.rx.clear()
            if (v >> 12) & 1:
                self.tb = 0
            if (v >> 13) & 1:
                for ln in self.lanes:
                    ln.div_acc = 0
        elif addr == R_FLAGS:
            # SPEC-AMBIGUITY: W1C in the same cycle as a set: host wins -> cleared.
            self.flags &= ~(v & 0x3FFF)
        elif addr == R_OWNER_LO:
            self.owner_lo = v
        elif addr == R_OWNER_HI:
            self.owner_hi = v
        elif addr == R_EVT:
            self.evt = v & 0xFF
        elif addr == R_FDLY:
            self.fdly = v & 0x81FF
        elif addr == R_RO:
            self.ro = v & 1
        elif 0x10 <= addr < 0x50:
            ln = self.lanes[(addr - 0x10) >> 4]
            off = addr & 15
            if off in _LANE_RW_MASK:
                ln.regs[off] = v & _LANE_RW_MASK[off]
            elif off == L_INSTR_LO:
                # INSTR_HI written earlier in the same edge is already visible here.
                ln.forced_next = (ln.regs[L_INSTR_HI] << 16) | v
        elif 0x50 <= addr < 0x60:
            t = self.tdc[(addr - 0x50) >> 3]
            off = addr & 7
            if off == T_TCTRL:
                if not (t["tctrl"] >> 4) & 1 and (v >> 4) & 1:
                    t["evcount"] = t["glcount"] = 0
                t["tctrl"] = v & 0x07FF
            elif off == T_WINDOW:
                t["window"] = v & 0x1FF

    # ------------------------------------------------------------------ helpers
    def load(self, imem: dict | list, regs: dict | None = None):
        """Direct (zero-latency) load for unit tests: applies at the next step."""
        items = imem.items() if isinstance(imem, dict) else enumerate(imem)
        for a, w in items:
            self.write_imem(a, w)
        for a, v in (regs or {}).items():
            self.write_reg(a, v)

    def run(self, n: int, inputs: dict | None = None, trace: list | None = None):
        for _ in range(n):
            out = self.step(inputs)
            if trace is not None:
                trace.append(dict(out))
        return self.outputs
