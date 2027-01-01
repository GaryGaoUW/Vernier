"""Per-opcode behaviour (spec §5.1-§5.8), hand-computed expectations.

Timeline convention (helpers.boot): boot() runs the commit edge; with DIV=1.0 the
k-th following step() executes the k-th instruction. Inputs given to step() at edge
k are first seen by the instruction executing at edge k+2 (2-FF sync).
"""

from helpers import L, LaneCfg, boot, pins

from iss import lane_base, tdc_base
from iss.model import R_EVT, R_FDLY, L_X


def run(v, n, inp=None):
    for _ in range(n):
        v.step(inp)


# ---------------------------------------------------------------- JMP (§5.1)

def test_jmp_x_dec_loop():
    v = boot(["set x, 3", "jmp x--, 1"])
    trace = []
    for _ in range(5):
        v.step()
        trace.append((L(v).pc, L(v).x))
    assert trace == [(1, 3), (1, 2), (1, 1), (1, 0), (2, 0xFFFF)]


def test_jmp_y_dec_always_decrements():
    v = boot(["jmp y--, 9"])
    v.step()
    assert (L(v).pc, L(v).y) == (1, 0xFFFF)  # not taken (Y==0) but decremented


def test_jmp_conditions():
    cases = [
        (["set x, 0", "jmp !x, 5"], 5),
        (["set x, 1", "jmp !x, 5"], 2),
        (["set y, 0", "jmp !y, 6"], 6),
        (["set y, 2", "jmp !y, 6"], 2),
        (["jmp 29"], 29),
        ([0x00020 | 29], 29),  # reserved addr bit 5 ignored (v1.5)
    ]
    for prog, pc in cases:
        v = boot(prog)
        run(v, len(prog))
        assert L(v).pc == pc, prog
    v = boot(["set x, 1", "set y, 1", "jmp x!=y, 9"])
    run(v, 3)
    assert L(v).pc == 3
    v = boot(["set x, 1", "set y, 2", "jmp x!=y, 9"])
    run(v, 3)
    assert L(v).pc == 9


def test_jmp_pin_uses_synchronised_input():
    # JMP_PIN = 9 -> uio_in[1]; level present from the boot edge on.
    inp = pins(uio=0x02)
    v = boot(["jmp pin, 7", "jmp pin, 7"], LaneCfg(jmp_pin=9), inputs=inp)
    v.step(inp)
    assert L(v).pc == 1  # edge 1 still sees sync2 = 0
    v.step(inp)
    assert L(v).pc == 7


def test_jmp_not_osre():
    v = boot(["jmp !osre, 5", "pull block", "jmp !osre, 6"], tx=[0x1234])
    v.step()
    assert L(v).pc == 1  # osr_cnt = 16 (empty), PULL_THR 0 -> 16
    v.step()
    assert (L(v).osr, L(v).osr_cnt) == (0x1234, 0)
    v.step()
    assert L(v).pc == 6


# ---------------------------------------------------------------- WAIT (§5.2)

def test_wait_gpio_stall_and_sync_latency():
    v = boot(["wait 1 gpio 3", "set x, 1"])
    run(v, 5)
    assert L(v).pc == 0 and L(v).stalled
    v.step(pins(ui=0x08))  # edge 6: pin captured in sync1
    v.step(pins(ui=0x08))  # edge 7: sync2
    assert L(v).pc == 0
    v.step(pins(ui=0x08))  # edge 8: instruction sees it
    assert L(v).pc == 1 and not L(v).stalled


def test_wait_pin_relative_to_in_base():
    inp = pins(uio=0x04)  # P10
    v = boot(["wait 1 pin 2", "set x, 1"], LaneCfg(in_base=8), inputs=inp)
    v.step(inp)
    assert L(v).pc == 0
    v.step(inp)
    assert L(v).pc == 1
    # wrong pin never satisfies
    inp = pins(uio=0x02)
    v = boot(["wait 1 pin 2"], LaneCfg(in_base=8), inputs=inp)
    run(v, 10, inp)
    assert L(v).pc == 0


def test_wait_pin_index_wraps_mod16():
    inp = pins(ui=0x01)  # P0 = IN_BASE(15) + 1
    v = boot(["wait 1 pin 1", "set x, 1"], LaneCfg(in_base=15), inputs=inp)
    run(v, 2, inp)
    assert L(v).pc == 1


def test_wait_evt_pol1_clears_flag():
    v = boot(["wait 1 evt 5", "set x, 1"])
    run(v, 3)
    assert L(v).pc == 0
    v.write_reg(R_EVT, 0x20)
    v.step()  # host write commits
    assert v.evt == 0x20 and L(v).pc == 0
    v.step()  # wait completes and clears EVT[5]
    assert L(v).pc == 1 and v.evt == 0


def test_wait_evt_pol0():
    v = boot(["wait 0 evt 2", "set x, 1"])
    v.step()
    assert L(v).pc == 1
    v = boot(["wait 0 evt 2"], regs={R_EVT: 0x04})
    run(v, 4)
    assert L(v).pc == 0 and v.evt == 0x04  # pol=0 never clears


def test_wait_tdc():
    v = boot(["wait 1 tdc 1", "set x, 1"])
    run(v, 3)
    assert L(v).pc == 0
    v.inject_tdc_event(1, 0x1234, 0x0042)
    v.step()  # valid after this edge
    assert L(v).pc == 0 and v.tdc[1]["valid"]
    v.step()
    assert L(v).pc == 1 and v.tdc[1]["valid"]  # WAIT does not pop
    v = boot(["wait 0 tdc 0", "set x, 1"])
    v.step()
    assert L(v).pc == 1


def test_wait_time():
    v = boot(["set x, 10", "wait 1 time 0", "set y, 1"])
    # instruction at edge k sees TB = k-1 (TB reset at the boot edge)
    run(v, 10)
    assert L(v).pc == 1
    v.step()  # edge 11 sees TB = 10 -> reached
    assert L(v).pc == 2


def test_wait_time_modular():
    # X = 0xFFFF, TB = 1 at edge 2: (1 - 0xFFFF) mod 2^16 = 2 < 2^15 -> passes
    v = boot(["mov x, ~null", "wait 0 time 0", "set y, 1"])
    run(v, 2)
    assert L(v).pc == 2
    v = boot(["mov x, ~null", "sub x, 31", "wait 1 time 0"])  # X = 0xFFE0
    run(v, 3)  # edge 3: TB = 2, 2 - 0xFFE0 = 0x22 -> reached
    assert L(v).pc == 3


# ---------------------------------------------------------------- IN (§5.3)

def test_in_left_and_right():
    v = boot(["set x, 5", "set y, 3", "in x, 3", "in y, 2"])
    run(v, 4)
    assert (L(v).isr, L(v).isr_cnt) == (23, 5)
    v = boot(["set x, 5", "set y, 3", "in x, 3", "in y, 2"], LaneCfg(in_shr=True))
    run(v, 4)
    assert (L(v).isr, L(v).isr_cnt) == (0xE800, 5)


def test_in_n16_and_count_saturates():
    v = boot(["set x, 5", "in x, 16", "in x, 4"])
    run(v, 2)
    assert (L(v).isr, L(v).isr_cnt) == (5, 16)
    v.step()
    assert (L(v).isr, L(v).isr_cnt) == (0x55, 16)


def test_in_n_field_17_to_31_means_16():
    from iss.isa import in_
    w = in_("x", 1) & ~31 | 25
    v = boot(["set x, 7", w])
    run(v, 2)
    assert (L(v).isr, L(v).isr_cnt) == (7, 16)


def test_in_sources():
    inp = pins(ui=0xF0)
    v = boot(["set y, 0", "in pins, 4"], LaneCfg(in_base=4), inputs=inp)
    run(v, 2, inp)
    assert L(v).isr == 0xF
    v = boot(["set y, 0", "set y, 0", "in tb, 16"])
    run(v, 3)
    assert L(v).isr == 2
    v = boot(["set x, 3", "in x, 2", "in isr, 4"])
    run(v, 3)
    assert L(v).isr == 0x33 and L(v).isr_cnt == 6
    v = boot(["mov osr, ~null", "in osr, 4"])
    run(v, 2)
    assert L(v).isr == 0xF
    v = boot(["set x, 31", "in x, 5", "in null, 3"])
    run(v, 3)
    assert (L(v).isr, L(v).isr_cnt) == (31 << 3, 8)


def test_autopush():
    v = boot(["set x, 10", "in x, 4", "in x, 4"], LaneCfg(autopush=True, push_thr=8))
    run(v, 3)
    assert list(L(v).rx) == [0xAA] and (L(v).isr, L(v).isr_cnt) == (0, 0)


def test_autopush_stalls_when_rx_full():
    cfg = LaneCfg(autopush=True, push_thr=4, wrap_top=1, wrap_bottom=1)
    v = boot(["set x, 1", "in x, 4"], cfg)
    run(v, 5)
    assert list(L(v).rx) == [1, 1, 1, 1]
    v.step()
    assert L(v).stalled and (L(v).isr, L(v).isr_cnt) == (0, 0) and L(v).pc == 1
    assert v.rxf_pop(0) == 1
    v.step()  # pop commits at this edge; lane still sees full RX
    assert len(L(v).rx) == 3 and L(v).stalled
    v.step()
    assert len(L(v).rx) == 4 and not L(v).stalled


# ---------------------------------------------------------------- OUT (§5.4)

def test_out_left_right():
    v = boot(["pull block", "out x, 4", "out y, 12"], tx=[0xB234])
    run(v, 2)
    assert (L(v).x, L(v).osr, L(v).osr_cnt) == (0xB, 0x2340, 4)
    v.step()
    assert (L(v).y, L(v).osr, L(v).osr_cnt) == (0x234, 0, 16)
    v = boot(["pull block", "out x, 4", "out y, 16"], LaneCfg(out_shr=True), tx=[0xB234])
    run(v, 2)
    assert (L(v).x, L(v).osr, L(v).osr_cnt) == (4, 0x0B23, 4)
    v.step()
    assert (L(v).y, L(v).osr, L(v).osr_cnt) == (0x0B23, 0, 16)


def test_out_pins_limited_by_out_count():
    cfg = LaneCfg(out_shr=True, out_base=2, out_count=3)
    v = boot(["pull block", "out pins, 5"], cfg, tx=[0x16])
    run(v, 2)
    assert L(v).pin_out == 0x18 and v.outputs["uo_out"] == 0x18


def test_out_pins_fewer_bits_than_group():
    cfg = LaneCfg(out_shr=True, out_base=0, out_count=4, set_base=0, set_count=5)
    v = boot(["set pins, 31", "pull block", "out pins, 2"], cfg, tx=[0])
    run(v, 3)
    assert L(v).pin_out == 0x1C


def test_out_pindirs_and_uio_oe():
    cfg = LaneCfg(out_shr=True, out_base=8, out_count=8)
    v = boot(["pull block", "out pindirs, 8"], cfg, tx=[0x00A5])
    run(v, 2)
    assert L(v).pin_dir == 0xA500 and v.outputs["uio_oe"] == 0xA5


def test_out_pc_overrides_wrap():
    cfg = LaneCfg(out_shr=True, wrap_top=1, wrap_bottom=0)
    v = boot(["pull block", "out pc, 6"], cfg, tx=[0x0009])
    run(v, 2)
    assert L(v).pc == 9


def test_out_pc_uses_low_5_bits():
    v = boot(["pull block", "out pc, 6"], LaneCfg(out_shr=True), tx=[0x0029])
    run(v, 2)
    assert L(v).pc == 9  # d = 0x29 -> d[4:0] (v1.5)


def test_out_isr_fdly_null():
    v = boot(["pull block", "out isr, 3", "out fdly, 9", "out null, 4"],
             LaneCfg(out_shr=True), tx=[0xFFFD])
    run(v, 2)
    assert (L(v).isr, L(v).isr_cnt) == (5, 3)
    v.step()
    assert v.fdly == 0x1FF and v.read_reg(R_FDLY) == 0x1FF
    v.step()
    assert L(v).osr_cnt == 16 and L(v).osr == 0


def test_autopull():
    v = boot(["out x, 1", "out y, 1"], LaneCfg(autopull=True), tx=[0x8001])
    v.step()
    assert (L(v).x, L(v).osr, L(v).osr_cnt) == (1, 0x0002, 1) and len(L(v).tx) == 0
    v.step()
    assert (L(v).y, L(v).osr_cnt) == (0, 2)


def test_autopull_threshold_refill():
    cfg = LaneCfg(autopull=True, pull_thr=8, out_shr=True)
    v = boot(["out x, 8", "out y, 8"], cfg, tx=[0x1234, 0x5678])
    run(v, 2)
    assert (L(v).x, L(v).y) == (0x34, 0x78)  # second OUT refilled (osr_cnt 8 >= 8)
    assert len(L(v).tx) == 0


def test_autopull_stall_applies_side_set_and_waits():
    cfg = LaneCfg(autopull=True, side_count=1, side_base=3)
    v = boot(["out x, 4 side 1", "set y, 1"], cfg)
    v.step()
    assert L(v).stalled and L(v).pc == 0 and v.outputs["uo_out"] == 0x08
    v.txf_push(0, 0xC000)
    v.step()
    assert L(v).pc == 0  # FIFO non-empty only after this edge
    v.step()
    assert L(v).pc == 1 and L(v).x == 0xC


# ---------------------------------------------------------------- PUSH/PULL (§5.5)

def test_push_pull_basic():
    v = boot(["set x, 31", "in x, 16", "push block"])
    run(v, 3)
    assert list(L(v).rx) == [31] and (L(v).isr, L(v).isr_cnt) == (0, 0)


def test_push_iffull_noop():
    v = boot(["set x, 1", "in x, 4", "push iffull block"], LaneCfg(push_thr=8))
    run(v, 3)
    assert list(L(v).rx) == [] and (L(v).isr, L(v).isr_cnt) == (1, 4) and L(v).pc == 3


def test_push_full_noblock_drops_and_block_stalls():
    cfg = LaneCfg(wrap_top=1, wrap_bottom=1)
    v = boot(["set x, 7", "push block"], cfg)
    run(v, 5)
    assert list(L(v).rx) == [0, 0, 0, 0]
    v.step()
    assert L(v).stalled
    v = boot(["set x, 1", "push noblock", "push noblock", "push noblock", "push noblock",
              "in x, 3", "push noblock"])
    run(v, 7)
    assert list(L(v).rx) == [0, 0, 0, 0] and (L(v).isr, L(v).isr_cnt) == (0, 0)
    assert L(v).pc == 7


def test_pull_noblock_empty_copies_x():
    v = boot(["set x, 9", "pull noblock"])
    run(v, 2)
    assert (L(v).osr, L(v).osr_cnt) == (9, 0)


def test_pull_ifempty():
    v = boot(["pull ifempty block", "pull ifempty block"], tx=[0x11, 0x22])
    run(v, 2)
    assert L(v).osr == 0x11 and list(L(v).tx) == [0x22]  # 2nd: osr_cnt 0 < 16 -> no-op


def test_pull_block_stalls():
    v = boot(["pull block"])
    run(v, 3)
    assert L(v).stalled and L(v).pc == 0 and L(v).osr_cnt == 16


# ---------------------------------------------------------------- MOV (§5.6)

def test_mov_sources():
    inp = pins(ui=0x81, uio=0x80)  # P0, P7, P15
    v = boot(["set y, 0", "mov x, pins"], LaneCfg(in_base=1), inputs=inp)
    run(v, 2, inp)
    # bit i = P[(1+i) mod 16]: P7 -> bit 6, P15 -> bit 14, P0 -> bit 15
    assert L(v).x == (1 << 6) | (1 << 14) | (1 << 15)
    v = boot(["mov x, status"])
    v.step()
    assert L(v).x == 2  # TX empty, RX not full
    v = boot(["mov x, status"], tx=[1])
    v.step()
    assert L(v).x == 3
    v = boot(["set x, 3", "mov y, x", "mov isr, ~y", "mov osr, ::y", "mov x, null"])
    run(v, 5)
    assert (L(v).y, L(v).isr, L(v).osr, L(v).x) == (3, 0xFFFC, 0xC000, 0)
    assert (L(v).isr_cnt, L(v).osr_cnt) == (0, 0)
    v = boot(["set y, 0", "set y, 0", "set y, 0", "mov x, tb"])
    run(v, 4)
    assert L(v).x == 3
    v = boot(["mov x, isr", "mov y, osr"])
    run(v, 2)
    assert (L(v).x, L(v).y) == (0, 0)


def test_mov_evts():
    v = boot(["mov x, evts", "mov y, ~evts"], regs={R_EVT: 0xA5})
    run(v, 2)
    assert (L(v).x, L(v).y) == (0xA5, 0xFF5A)


def test_mov_destinations():
    cfg = LaneCfg(out_base=14, out_count=4)
    v = boot(["mov pins, ~null", "mov x, ~null", "mov fdly, x", "mov pc, x"], cfg)
    run(v, 1)
    assert L(v).pin_out == 0xC003  # pins 14,15,0,1
    run(v, 2)
    assert v.fdly == 0x1FF
    v.step()
    assert L(v).pc == 31  # v[4:0] (v1.5)


def test_mov_tdc_owner_pops():
    v = boot(["mov x, tdcc0", "mov y, tdcf0", "mov isr, tdcf0"])
    v.inject_tdc_event(0, 0x1234, 0x0105)
    v.step()  # event valid after edge 1; mov x, tdcc0 at edge 1 still sees 0
    assert L(v).x == 0
    v = boot(["set x, 0", "mov x, tdcc0", "mov y, tdcf0", "mov isr, tdcf0"])
    v.inject_tdc_event(0, 0x1234, 0x0105)
    run(v, 3)
    assert (L(v).x, L(v).y) == (0x1234, 0x8105) and not v.tdc[0]["valid"]
    v.step()
    # popped: TDCF reads 0 while not valid (spec 12, RTL fine_word = valid ? fine_q : 0)
    assert L(v).isr == 0
    assert v.tdc[0]["coarse"] == 0x1234  # TDCC keeps its value


def test_mov_tdcf_reads_zero_when_not_valid():
    """Spec 12: TDCF returns 0 while the pending event is not valid, before any
    event, after the owner's pop, and for a non-owner after the owner popped;
    TDCC keeps the coarse value of the last accepted event."""
    tc = tdc_base(0)
    prog = ["set x, 0", "mov x, tdcf0", "mov y, tdcf0", "mov isr, tdcf0", "mov osr, tdcc0"]
    v = boot(prog)
    run(v, 2)
    assert L(v).x == 0  # no event yet
    v = boot(prog, regs={tc: 0x0700})  # OWNER = lane 0
    v.inject_tdc_event(0, 0x0ABC, 0x6123)
    run(v, 5)
    lv = L(v)
    assert lv.x == 0xE123            # valid word (bit 15 set), popped by the owner
    assert (lv.y, lv.isr) == (0, 0)  # not valid any more -> 0
    assert lv.osr == 0x0ABC          # coarse retained
    # non-owner lane 1 reads the word without popping; 0 once the owner popped
    # (event valid after edge 1; at edge 2 the owner pops and lane 1 still sees
    # the start-of-cycle word; at edge 4 lane 1 reads 0)
    v = boot(["set y, 5", "mov x, tdcf0", "set y, 6", "mov y, tdcf0"], lane=1, regs={tc: 0x0700},
             extra_lanes={0: (["set y, 1", "mov x, tdcf0"], LaneCfg(), 8, ())})
    v.inject_tdc_event(0, 0x0001, 0x0042)
    run(v, 4)
    assert L(v, 0).x == 0x8042 and not v.tdc[0]["valid"]
    assert L(v, 1).x == 0x8042 and L(v, 1).y == 0


def test_mov_tdc_non_owner_does_not_pop():
    tc = tdc_base(1)
    v = boot(["set x, 0", "mov y, tdcf1", "mov x, tdcc1"], regs={tc: 0x0700 | (2 << 5)})
    v.inject_tdc_event(1, 0x0777, 0x4001)
    run(v, 3)
    assert (L(v).y, L(v).x) == (0xC001, 0x0777) and v.tdc[1]["valid"]


# ---------------------------------------------------------------- EVT (§5.7)

def test_evt_set_clr():
    v = boot(["evt set 3", "evt clr 3"])
    v.step()
    assert v.evt == 0x08
    v.step()
    assert v.evt == 0


def test_evt_set_wait():
    v = boot(["evt set 2 wait", "set x, 1"])
    v.step()
    assert v.evt == 0x04 and L(v).stalled
    run(v, 3)
    assert L(v).pc == 0
    v.write_reg(R_EVT, 0)
    v.step()
    assert v.evt == 0 and L(v).pc == 0
    v.step()
    assert L(v).pc == 1 and v.evt == 0  # set happened only once


def test_evt_set_wait_bit_cleared_by_pc_write():
    """Spec 12: the hidden set-wait bit is cleared by a PC write. A forced JMP
    moves a lane stuck in `evt set 2 wait`; the next `evt set 3 wait` must set
    EVT3 again (formal lane job, RTL fixed to match)."""
    from iss import assemble
    v = boot(["evt set 2 wait", "set x, 0", "evt set 3 wait", "set x, 0"])
    v.step()
    assert v.evt == 0x04 and L(v).stalled
    v.force_instr(0, assemble(["jmp 2"], 0, False)[0])
    run(v, 4)
    assert v.evt & 0x08, "second set-wait must set its flag"
    assert L(v).pc == 2 and L(v).stalled


def test_evt_same_cycle_set_wins_then_host():
    v2 = boot(["evt clr 1"], extra_lanes={1: (["evt set 1"], LaneCfg(start=8), 8, ())},
              regs={R_EVT: 0x02})
    v2.step()
    assert v2.evt == 0x02  # clear and set same cycle: set wins
    v3 = boot(["evt clr 1"], extra_lanes={1: (["evt set 1"], LaneCfg(start=8), 8, ())})
    v3.write_reg(R_EVT, 0x80)
    v3.step()
    assert v3.evt == 0x80  # host write replaces the lanes' result


# ---------------------------------------------------------------- SET / ALU (§5.8)

def test_set():
    cfg = LaneCfg(set_base=14, set_count=7)  # SET_COUNT > 5 means 5
    v = boot(["set pins, 31", "set pindirs, 21", "set x, 17", "set y, 30"], cfg)
    run(v, 4)
    assert L(v).pin_out == 0xC007  # pins 14,15,0,1,2
    assert L(v).pin_dir == 0x4005  # 0b10101 -> pins 14, 0, 2
    assert (L(v).x, L(v).y) == (17, 30)


def test_alu():
    v = boot(["set x, 3", "set y, 5", "add x, y", "sub x, y", "sub x, y", "add x, 31",
              "sub x, 1", "add y, 2", "sub y, 9"])
    trace = []
    for _ in range(9):
        v.step()
        trace.append((L(v).x, L(v).y))
    assert trace[2:] == [(8, 5), (3, 5), (0xFFFE, 5), (29, 5), (28, 5), (28, 7),
                         (28, 0xFFFE)]


def test_debug_regs_readback():
    v = boot(["set x, 9", "set y, 10", "jmp 2"])
    run(v, 3)
    b = lane_base(0)
    assert v.read_reg(b + L_X) == 9 and v.read_reg(b + L_X + 1) == 10
    assert v.read_reg(b + 7) == 2
