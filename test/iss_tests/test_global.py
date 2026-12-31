"""Illegal encodings, host registers, FIFOs, owner mux, EVT/FDLY priority, TDC regs."""

import pytest
from helpers import L, LaneCfg, boot, ctrl, lane_base, pins

from iss import Vernier, asm, tdc_base
from iss.model import (R_CTRL, R_EVT, R_FDLY, R_FLAGS, R_FSTAT, R_ID, R_OWNER_HI,
                       R_OWNER_LO, R_TB, T_EVCOUNT, T_GLCOUNT, T_LAST_C, T_LAST_F,
                       T_TCTRL, T_WINDOW)

ILLEGAL = {
    **{f"op{op}": op << 16 for op in range(9, 16)},
    "in src 5": 0x20500 | 4,
    "mov op 3": 0x500C1,
    **{f"mov src {s}": 0x50100 | s for s in (13, 20, 31)},
    "mov dst 7": 0x50701,
    **{f"set dst {d}": 0x70000 | (d << 8) | 3 for d in (3, 5, 6, 7)},
    "alu fn 6": 0x80601,
    "alu fn 7": 0x80701,
    **{f"wait src {s}": 0x10000 | (s << 7) for s in (5, 6, 7)},
}


@pytest.mark.parametrize("name", list(ILLEGAL))
def test_illegal_halts_without_effects(name):
    cfg = LaneCfg(side_count=2, side_base=0, set_count=5)
    w = ILLEGAL[name] | (0b11000 << 11)  # side bits set: must not be applied
    v = boot(["set x, 5", "set pins, 0", w, "set x, 9"], cfg, lane=2)
    v.step()
    v.step()
    ln = L(v, 2)
    snap = (ln.x, ln.y, ln.isr, ln.isr_cnt, ln.osr, ln.osr_cnt, ln.pin_out, ln.pin_dir)
    v.step()
    assert ln.halted and v.flags == 1 << 10 and ln.pc == 2, name
    assert (ln.x, ln.y, ln.isr, ln.isr_cnt, ln.osr, ln.osr_cnt, ln.pin_out, ln.pin_dir) == snap
    for _ in range(4):
        v.step()
    assert ln.pc == 2 and ln.x == 5
    assert v.read_reg(lane_base(2) + 7) == 0x202


def test_reserved_bits_ignored():
    # set x, 5 with reserved bits [7:5] set; jmp with [7:6] set; push with [7:0] set
    v = boot([0x701E5, 0x000C2, 0x401FF], LaneCfg())
    run(v, 2)
    assert L(v).x == 5 and L(v).pc == 2
    v.step()
    assert list(L(v).rx) == [0] and not L(v).halted


# ---------------------------------------------------------------- registers

def test_reset_values_and_readback():
    v = Vernier()
    assert v.read_reg(R_ID) == 0x5601
    assert v.read_reg(R_FSTAT) == 0x0F00
    b = lane_base(1)
    assert [v.read_reg(b + i) for i in range(12)] == [1, 0, 31, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    assert v.read_reg(tdc_base(0) + T_TCTRL) == 0x0700
    assert v.read_reg(tdc_base(1) + T_WINDOW) == 383
    assert v.read_reg(0x0A) == 0 and v.read_reg(0xFF) == 0 and v.read_reg(0x1C) == 0


def test_register_masks():
    v = Vernier()
    b = lane_base(3)
    for off in range(12):
        v.write_reg(b + off, 0xFFFF)
    v.write_reg(R_CTRL, 0x00F3)
    v.write_reg(R_FDLY, 0xFFFF)
    v.write_reg(R_EVT, 0xFFFF)
    v.write_reg(R_TB, 0x1234)
    v.write_reg(R_ID, 0)
    v.write_reg(tdc_base(0) + T_TCTRL, 0xFFFF)
    v.step()
    got = [v.read_reg(b + i) for i in range(12)]
    # EXECCTRL reads back all bits (6-bit WRAP fields); START is 5 bits (v1.5)
    assert got[:7] == [0xFFFF, 0xFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x7FF, 0x1F]
    assert got[7] & 0x1F == got[7] & 0xFF  # PC field is 5 bits
    assert got[8] == 0xF and got[9] == 0
    assert v.read_reg(R_CTRL) == 3  # W1P fields read 0
    assert v.read_reg(R_FDLY) == 0x81FF and v.read_reg(R_EVT) == 0xFF
    assert v.read_reg(R_ID) == 0x5601 and v.read_reg(R_TB) != 0x1234
    assert v.read_reg(tdc_base(0) + T_TCTRL) == 0x07FF


def test_tb_counts_and_resets():
    v = Vernier()
    run(v, 5)
    assert v.read_reg(R_TB) == 5
    v.write_reg(R_CTRL, ctrl(tb_rst=True))
    v.step()
    assert v.read_reg(R_TB) == 0
    v.tb = 0xFFFF
    v.step()
    assert v.tb == 0


# ---------------------------------------------------------------- FIFOs

def test_txf_overflow_and_fstat():
    v = Vernier()
    for i in range(5):
        v.txf_push(1, i)
    v.step()
    assert list(L(v, 1).tx) == [0, 1, 2, 3]
    assert v.flags == 1 << 1
    assert v.read_reg(R_FSTAT) == (0x0F00 & ~(1 << 9)) | (1 << 13)
    v.write_reg(R_FLAGS, 0x2)
    v.step()
    assert v.flags == 0


def test_rxf_underflow():
    v = Vernier()
    assert v.rxf_pop(2) == 0
    v.step()
    assert v.flags == 1 << 6


def test_rxf_pop_order():
    v = boot(["set x, 1", "in x, 16", "push block", "set x, 2", "in x, 16", "push block"])
    run(v, 6)
    assert v.read_reg(R_FSTAT) & 1
    assert v.rxf_pop(0) == 1 and v.rxf_pop(0) == 2 and v.rxf_pop(0) == 0
    v.step()
    assert len(L(v).rx) == 0 and v.flags == 1 << 4


def test_fclr():
    v = boot(["set x, 1", "in x, 16", "push block"], tx=[1, 2])
    run(v, 3)
    v.write_reg(R_CTRL, ctrl(en=1, fclr=1))
    v.step()
    assert len(L(v).tx) == 0 and len(L(v).rx) == 0


def test_host_push_and_lane_pop_same_cycle_when_full():
    # SPEC-AMBIGUITY reading: "full" judged at the start of the cycle -> dropped.
    v = boot(["pull block"], tx=[1, 2, 3, 4], en=0)
    v.write_reg(R_CTRL, ctrl(en=1))
    v.step()
    v.txf_push(0, 5)
    v.step()  # lane pops 1, host push sees full
    assert list(L(v).tx) == [2, 3, 4] and v.flags & 1


# ---------------------------------------------------------------- pins / owner mux

def test_owner_mux():
    cfg1 = LaneCfg(start=8, set_base=0, set_count=1)
    cfg0 = LaneCfg(set_base=8, set_count=2)
    v = boot(["set pindirs, 3", "set pins, 1"], cfg0,
             extra_lanes={1: (["set pins, 1", "set pindirs, 0"], cfg1, 8, ())})
    run(v, 2)
    assert v.outputs == {"uo_out": 0, "uio_out": 1, "uio_oe": 3}  # P0 owned by lane 0
    v.write_reg(R_OWNER_LO, 0x0001)  # P0 -> lane 1
    v.write_reg(R_OWNER_HI, 0x0004)  # P9 -> lane 1
    v.step()
    assert v.outputs == {"uo_out": 1, "uio_out": 1, "uio_oe": 1}


def test_uo_out7_not_driven():
    cfg = LaneCfg(set_base=5, set_count=3)
    v = boot(["set pins, 7"], cfg)
    v.step()
    assert L(v).pin_out == 0xE0 and v.outputs["uo_out"] == 0x60


def test_pindir_low_bits_no_effect():
    v = boot(["set pindirs, 31"], LaneCfg(set_count=5))
    v.step()
    assert L(v).pin_dir == 0x1F and v.outputs["uio_oe"] == 0


def test_sync_two_cycles():
    v = Vernier()
    v.step(pins(ui=0x10))
    assert v.sync2 == 0 and v.sync1 == 0x10
    v.step(pins(ui=0x00))
    assert v.sync2 == 0x10


# ---------------------------------------------------------------- FDLY / EVT priority

def test_fdly_priority_lowest_lane_then_host():
    lanes = {1: (["set x, 2", "mov fdly, x"], LaneCfg(start=8), 8, ())}
    v = boot(["set x, 1", "mov fdly, x"], extra_lanes=lanes)
    run(v, 2)
    assert v.fdly == 1
    v = boot(["set x, 1", "mov fdly, x"], extra_lanes=lanes, regs={R_FDLY: 0x8000})
    v.step()
    v.write_reg(R_FDLY, 0x8077)
    v.step()
    assert v.fdly == 0x8077


def test_fdly_lane_write_keeps_en():
    v = boot(["mov fdly, ~null"], regs={R_FDLY: 0x8000})
    v.step()
    assert v.read_reg(R_FDLY) == 0x81FF


# ---------------------------------------------------------------- TDC injection

def test_tdc_overrun_and_counters():
    v = Vernier()
    tb = tdc_base(0)
    v.inject_tdc_event(0, 10, 0x0001)
    v.step()
    v.inject_tdc_event(0, 11, 0x2002)  # glitch flag
    v.step()
    assert v.tdc[0]["word"] == 0x8001 and v.tdc[0]["coarse"] == 10
    assert v.flags == 1 << 12
    assert [v.read_reg(tb + o) for o in (T_EVCOUNT, T_GLCOUNT, T_LAST_C, T_LAST_F)] == \
        [2, 1, 11, 0xA002]


def test_tdc_freeze_and_en_clears_counts():
    v = Vernier()
    tb = tdc_base(1)
    v.inject_tdc_event(1, 1, 0)
    v.step()
    v.write_reg(tb + T_TCTRL, 0x0700 | 0x80)  # FREEZE
    v.step()
    v.inject_tdc_event(1, 2, 0)
    v.step()
    assert v.read_reg(tb + T_EVCOUNT) == 1 and not v.flags
    v.write_reg(tb + T_TCTRL, 0x0700 | 0x10)  # EN 0 -> 1
    v.step()
    assert v.read_reg(tb + T_EVCOUNT) == 0


def test_host_evt_write_and_lane_wait_same_cycle():
    v = boot(["wait 1 evt 0", "set x, 1"], regs={R_EVT: 0x01})
    v.write_reg(R_EVT, 0x03)
    v.step()  # wait completes (clears bit 0) but host write replaces -> 0x03
    assert L(v).pc == 1 and v.evt == 0x03


def run(v, n, inp=None):
    for _ in range(n):
        v.step(inp)


def test_asm_helpers_available():
    assert asm("jmp 1") == 1
