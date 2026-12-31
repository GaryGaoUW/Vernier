"""Divider, delay, side-set, wrap, forced instruction, RESTART, EN (spec §4, §5.9)."""

import pytest
from helpers import L, LaneCfg, boot, ctrl, lane_base, pins

from iss import Vernier, asm
from iss.model import L_INSTR_HI, L_INSTR_LO, R_CTRL, R_FLAGS


def tick_pattern(cfg, n):
    v = boot(["jmp 0"], cfg)
    pat = []
    for _ in range(n):
        t0 = L(v).ticks
        v.step()
        pat.append(L(v).ticks - t0)
    return pat


# ---------------------------------------------------------------- divider (§4.2)

def test_div_1_0():
    assert tick_pattern(LaneCfg(clkdiv_int=1), 8) == [1] * 8


def test_div_1_5():
    # acc: 256, 512-384=128 T, 384-384=0 T, 256, 128 T, 0 T
    assert tick_pattern(LaneCfg(clkdiv_int=1, clkdiv_frac=128), 9) == [0, 1, 1] * 3


def test_div_2_25():
    # DIV=576: acc 256, 512, 768->192 T, 448, 704->128 T, 384, 640->64 T, 320, 576->0 T
    assert tick_pattern(LaneCfg(clkdiv_int=2, clkdiv_frac=64), 9) == [0, 0, 1, 0, 1, 0, 1, 0, 1]


def test_div_int0_means_65536():
    pat = tick_pattern(LaneCfg(clkdiv_int=0), 65536 * 2)
    assert [i for i, t in enumerate(pat) if t] == [65535, 131071]


def test_div_int0_with_frac():
    # SPEC-AMBIGUITY reading: DIV = 65536*256 + FRAC
    pat = tick_pattern(LaneCfg(clkdiv_int=0, clkdiv_frac=128), 65538)
    assert [i for i, t in enumerate(pat) if t] == [65536]


def test_div_pin_toggle_observable():
    cfg = LaneCfg(clkdiv_int=1, clkdiv_frac=128, set_count=1, wrap_top=1)
    v = boot(["set pins, 1", "set pins, 0"], cfg)
    outs = [v.step()["uo_out"] & 1 for _ in range(6)]
    assert outs == [0, 1, 0, 0, 1, 0]


def test_clkdiv_write_does_not_reset_acc():
    cfg = LaneCfg(clkdiv_int=4)
    v = boot(["jmp 0"], cfg)
    v.step()
    v.step()  # acc = 512
    v.write_reg(lane_base(0), 3)  # DIV 768 from the next cycle
    v.step()  # acc 768 vs old DIV 1024: no tick
    assert L(v).ticks == 0 and L(v).div_acc == 768
    v.step()  # acc 1024 >= 768 -> tick, 256
    assert L(v).ticks == 1 and L(v).div_acc == 256


def test_div_rst_and_restart_reset_acc():
    v = boot(["jmp 0"], LaneCfg(clkdiv_int=4))
    v.step()
    v.step()
    v.write_reg(R_CTRL, ctrl(en=1, div_rst=True))
    v.step()
    assert L(v).div_acc == 0
    v.step()
    v.write_reg(R_CTRL, ctrl(en=1, restart=1))
    v.step()
    assert L(v).div_acc == 0


# ---------------------------------------------------------------- delay (§4.3)

def test_delay_cycles():
    v = boot(["set pins, 1 [3]", "set pins, 0"], LaneCfg(set_count=1))
    outs = [v.step()["uo_out"] & 1 for _ in range(6)]
    assert outs == [1, 1, 1, 1, 0, 0]


def test_delay_counts_ticks_not_cycles():
    v = boot(["set pins, 1 [1]", "set pins, 0"], LaneCfg(set_count=1, clkdiv_int=2))
    outs = [v.step()["uo_out"] & 1 for _ in range(7)]
    # ticks at edges 2, 4, 6: exec, delay, exec
    assert outs == [0, 1, 1, 1, 1, 0, 0]


def test_delay_not_counted_while_stalled():
    v = boot(["wait 1 gpio 0 [2]", "set x, 1"])
    run_in = [pins()] * 2 + [pins(ui=1)] * 10
    xs = []
    for inp in run_in[:9]:
        v.step(inp)
        xs.append(L(v).x)
    # input applied at edge 3 -> seen at edge 5 (wait completes), delay edges 6,7, set x at 8
    assert xs == [0, 0, 0, 0, 0, 0, 0, 1, 1]


def test_max_delay_depends_on_side_count():
    with pytest.raises(ValueError):
        asm("set x, 1 side 0 [16]", side_count=1)
    w = asm("set x, 1 side 1 [15]", side_count=1)
    v = boot([w, "set x, 2"], LaneCfg(side_count=1))
    xs = []
    for _ in range(18):
        v.step()
        xs.append(L(v).x)
    assert xs.index(2) == 16


# ---------------------------------------------------------------- side-set (§4.5)

def test_side_set_wins_over_out_on_same_pin():
    cfg = LaneCfg(side_count=1, side_base=0, out_base=0, out_count=2, out_shr=True)
    v = boot(["pull block side 0", "out pins, 2 side 0"], cfg, tx=[0b11])
    run(v, 2)
    assert L(v).pin_out == 0b10  # pin 0: side 0 wins; pin 1: OUT 1


def test_side_set_while_stalled():
    v = boot(["wait 1 gpio 0 side 1", "set x, 1 side 0"], LaneCfg(side_count=1, side_base=3))
    v.step()
    assert v.outputs["uo_out"] == 0x08 and L(v).stalled


def test_side_set_not_applied_during_delay_ticks():
    cfg = LaneCfg(side_count=2, side_base=0, set_base=4, set_count=1)
    v = boot(["set pins, 1 side 1 [2]", "set pins, 0 side 2"], cfg)
    outs = []
    for _ in range(5):
        v.step()
        outs.append(L(v).pin_out)
    assert outs == [0x11, 0x11, 0x11, 0x02, 0x00]  # IMEM[2] = jmp 0, side 0


def test_side_en_optional():
    cfg = LaneCfg(side_count=3, side_en=True, side_base=1)
    v = boot(["set x, 1 side 3", "set x, 2", "set x, 3 side 0"], cfg)
    outs = []
    for _ in range(3):
        v.step()
        outs.append(L(v).pin_out)
    assert outs == [0b110, 0b110, 0]


def test_side_pindir():
    cfg = LaneCfg(side_count=1, side_base=8, side_pindir=True)
    v = boot(["set x, 1 side 1"], cfg)
    v.step()
    assert L(v).pin_dir == 0x100 and L(v).pin_out == 0 and v.outputs["uio_oe"] == 1


def test_side_base_wraps():
    v = boot(["set x, 1 side 3"], LaneCfg(side_count=2, side_base=15))
    v.step()
    assert L(v).pin_out == 0x8001


def test_side_count_clamped_to_5():
    cfg = LaneCfg(side_count=7, side_base=0)  # >5 means 5 -> no delay bits
    v = boot([(7 << 16) | (0b10101 << 11) | 0x101], cfg)
    v.step()
    assert L(v).pin_out == 0b10101 and L(v).delay == 0


# ---------------------------------------------------------------- wrap / PC (§4.4)

def test_wrap():
    cfg = LaneCfg(wrap_bottom=2, wrap_top=4, start=2)
    v = boot(["jmp 0", "jmp 0", "add x, 1", "jmp !x, 30", "add y, 1"], cfg)
    pcs = []
    for _ in range(7):
        v.step()
        pcs.append(L(v).pc)
    assert pcs == [3, 4, 2, 3, 4, 2, 3]


def test_jmp_taken_at_wrap_top_overrides_wrap():
    cfg = LaneCfg(wrap_bottom=0, wrap_top=1)
    v = boot(["set x, 0", "jmp 7"], cfg)
    run(v, 2)
    assert L(v).pc == 7


def test_pc_increment_mod_32():
    cfg = LaneCfg(wrap_bottom=5, wrap_top=10, start=31)
    v = boot(None, cfg)
    v.imem[31] = asm("set x, 1")
    v.step()
    assert (L(v).pc, L(v).x) == (0, 1)


def test_wrap_fields_use_low_5_bits():
    # v1.5: WRAP fields are 6 bits in EXECCTRL and read back raw; only [4:0] are used
    cfg = LaneCfg(wrap_bottom=32 + 1, wrap_top=32 + 2)
    v = boot(["add x, 1", "add x, 2", "add x, 4", "add x, 8"], cfg)
    assert v.read_reg(lane_base(0) + 2) == (34 | (33 << 6))
    pcs = []
    for _ in range(5):
        v.step()
        pcs.append(L(v).pc)
    assert pcs == [1, 2, 1, 2, 1]
    assert L(v).x == 1 + 2 + 4 + 2 + 4


def test_reset_wrap_top_is_31():
    v = Vernier()
    for addr, text in ((30, "set x, 7"), (31, "set y, 1"), (0, "add x, 1")):
        v.write_imem(addr, asm(text))
    v.write_reg(lane_base(0) + 6, 30)
    v.write_reg(R_CTRL, ctrl(en=1, restart=1))
    v.step()
    pcs = []
    for _ in range(3):
        v.step()
        pcs.append(L(v).pc)
    assert pcs == [31, 0, 1]  # PC 31 == WRAP_TOP (reset) -> WRAP_BOTTOM (0)
    assert (L(v).x, L(v).y) == (8, 1)


# ---------------------------------------------------------------- forced (§5.9)

def force(v, lane, word):
    v.force_instr(lane, word)


def test_forced_executes_cycle_after_commit_regardless_of_en():
    v = boot(["jmp 0"], en=0)
    force(v, 0, asm("set x, 7 [5]"))
    v.step()  # commit edge e
    assert L(v).x == 0
    v.step()  # e+1: executes
    assert L(v).x == 7 and L(v).pc == 0 and L(v).delay == 0


def test_forced_jmp_sets_pc_and_hi_bits():
    v = boot(["jmp 0"], en=0)
    force(v, 0, asm("jmp 9"))
    run(v, 2)
    assert L(v).pc == 9
    force(v, 0, asm("add y, 3"))  # op 8: needs INSTR_HI = 8
    run(v, 2)
    assert L(v).y == 3 and v.read_reg(lane_base(0) + L_INSTR_HI) == 8
    assert v.read_reg(lane_base(0) + L_INSTR_LO) == 0


def test_instr_hi_is_held():
    v = boot(["jmp 0"], en=0)
    b = lane_base(0)
    v.write_reg(b + L_INSTR_HI, 7)  # SET
    v.step()
    v.write_reg(b + L_INSTR_LO, 0x0105)  # set x, 5
    run(v, 2)
    assert L(v).x == 5
    v.write_reg(b + L_INSTR_LO, 0x0106)
    run(v, 2)
    assert L(v).x == 6


def test_forced_stall_is_discarded_including_side_set():
    v = boot(["jmp 0"], LaneCfg(side_count=1, side_base=0), en=0)
    force(v, 0, asm("pull block side 1", side_count=1))
    run(v, 3)
    assert L(v).pin_out == 0 and L(v).osr_cnt == 16 and not L(v).stalled


def test_forced_side_set_applies():
    v = boot(["jmp 0"], LaneCfg(side_count=1, side_base=2), en=0)
    force(v, 0, asm("set x, 1 side 1", side_count=1))
    run(v, 2)
    assert L(v).pin_out == 0x4


def test_forced_illegal_halts_and_runs_while_halted():
    v = boot(["jmp 0"], en=0)
    force(v, 0, 0x90000)
    run(v, 2)
    assert L(v).halted and v.flags & 0x100
    force(v, 0, asm("set x, 3"))
    run(v, 2)
    assert L(v).x == 3 and L(v).halted


def test_forced_suppresses_normal_tick():
    v = boot(["add x, 1"], LaneCfg(wrap_top=0))
    run(v, 3)
    assert L(v).x == 3
    force(v, 0, asm("add y, 1"))
    v.step()  # commit: lane still executes normally
    assert L(v).x == 4
    v.step()  # forced cycle: normal tick lost
    assert (L(v).x, L(v).y) == (4, 1)
    v.step()
    assert L(v).x == 5


def test_forced_does_not_decrement_delay_but_divider_advances():
    v = boot(["set x, 1 [5]", "set x, 2"], LaneCfg(clkdiv_int=1))
    v.step()
    assert L(v).delay == 5
    force(v, 0, asm("set y, 1"))
    v.step()
    assert L(v).delay == 4
    acc0 = L(v).div_acc
    v.step()
    assert L(v).delay == 4 and L(v).y == 1 and L(v).ticks == 3
    assert L(v).div_acc == acc0  # DIV=256: acc += 256, tick, -256


def test_forced_not_taken_jmp_keeps_pc():
    v = boot(["jmp 0"], en=0)
    force(v, 0, asm("set x, 5"))
    run(v, 2)
    force(v, 0, asm("jmp !x, 30"))
    run(v, 2)
    assert L(v).pc == 0


# ---------------------------------------------------------------- RESTART / EN (§4.3)

def test_restart_resets_state_but_keeps_x_y_pins_fifos():
    cfg = LaneCfg(start=5, set_count=1)
    v = boot(["jmp 0"] * 5 + ["set x, 9", "set pins, 1", "in x, 4", "pull block", "jmp 9"],
             cfg, tx=[0xAAAA, 0xBBBB])
    run(v, 5)
    assert (L(v).pc, L(v).osr, L(v).isr_cnt) == (9, 0xAAAA, 4)
    v.write_reg(R_CTRL, ctrl(en=0, restart=1))
    v.step()
    ln = L(v)
    assert (ln.pc, ln.isr, ln.isr_cnt, ln.osr, ln.osr_cnt, ln.delay, ln.div_acc) == \
        (5, 0, 0, 0, 16, 0, 0)
    assert ln.x == 9 and ln.pin_out == 1 and list(ln.tx) == [0xBBBB]


def test_restart_clears_halt():
    v = boot([0xF0000])
    v.step()
    assert L(v).halted and v.read_reg(lane_base(0) + 7) == 0x200
    v.write_reg(R_CTRL, ctrl(en=1, restart=1))
    v.step()
    assert not L(v).halted
    # SPEC-AMBIGUITY reading: FLAGS.HALT is sticky (W1C), RESTART does not clear it
    assert v.flags & 0x100
    v.write_reg(R_FLAGS, 0x100)
    v.step()
    assert not v.flags & 0x100


def test_en0_freezes():
    v = boot(["add x, 1"], LaneCfg(wrap_top=0))
    run(v, 3)
    v.write_reg(R_CTRL, ctrl(en=0))
    v.step()  # still enabled during this edge
    x = L(v).x
    acc = L(v).div_acc
    run(v, 5)
    assert L(v).x == x == 4 and L(v).div_acc == acc


def test_reset_outputs_zero():
    v = Vernier()
    assert v.outputs == {"uo_out": 0, "uio_out": 0, "uio_oe": 0}


def run(v, n, inp=None):
    for _ in range(n):
        v.step(inp)


def test_restart_suppresses_execution_in_its_cycle():
    v = boot(["add x, 1"], LaneCfg(wrap_top=0))
    run(v, 2)
    v.write_reg(R_CTRL, ctrl(en=1, restart=1))
    v.step()
    assert L(v).x == 2  # no execution at the RESTART edge
    v.step()
    assert L(v).x == 3


def test_restart_discards_forced_instruction():
    v = boot(["jmp 0"], en=0)
    force(v, 0, asm("set x, 7"))
    v.step()  # commit; forced would execute at the next edge
    v.write_reg(R_CTRL, ctrl(restart=1))
    v.step()
    v.step()
    assert L(v).x == 0
