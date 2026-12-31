# SPDX-License-Identifier: Apache-2.0
"""Register map tests, written from docs/spec.md v1.5 section 3 (and 5.9 for INSTR_*).

Expected values come only from the table in tools/vernier/regs.py, which mirrors spec 3.
Run: cd test && make COCOTB_TEST_MODULES=test_regs
"""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ClockCycles

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from vernier import regs as R  # noqa: E402
from vernier.sim import setup  # noqa: E402

SEED = 0x1234

# Registers excluded from the generic RW pattern test (tested separately):
#   CTRL     W1P pulses with side effects
#   FLAGS    W1C
#   INSTR_LO write triggers a forced instruction
SPECIAL = {"CTRL", "FLAGS"} | {f"LANE{n}_INSTR_LO" for n in range(R.NLANES)}

RW_REGS = [mr for mr in R.REG_MAP.values() if mr.reg.rw_mask and mr.name not in SPECIAL]
RO_REGS = [mr for mr in R.REG_MAP.values() if mr.reg.is_read_only]


def h(v):
    return f"{v:#06x}"


async def restore_resets(d):
    for mr in RW_REGS:
        await d.write_reg(mr.addr, mr.reg.reset)


# SPEC-AMBIGUITY: fields with a documented value range smaller than the field
# (OUT_COUNT 0-16 in 5 bits, SET_COUNT 0-5 / SIDE_COUNT 0-5 in 3 bits,
# PUSH/PULL_THR, FDLY.TAP > 383) are expected to read back the raw value written;
# the clamping in spec 3.2 / 7 is read as describing behaviour, not storage.


@cocotb.test()
async def test_reset_values(dut):
    """Every mapped register reads its spec reset value (TB excluded: it counts)."""
    d, t, chk = await setup(dut)
    errs = []
    for mr in R.REG_MAP.values():
        if mr.name == "TB":
            continue
        v = await d.read1(mr.addr)
        # SPEC-AMBIGUITY: lane PC.stalled after reset is not specified explicitly;
        # "reset 0 unless noted" is applied (lanes are disabled after reset).
        if v != mr.reg.reset:
            errs.append(f"{mr.name} (0x{mr.addr:02X}) = {h(v)}, expected {h(mr.reg.reset)}")
    assert not errs, "reset values:\n  " + "\n  ".join(errs)
    chk.check()


@cocotb.test()
async def test_rw_patterns(dut):
    """Each RW register: write patterns, read back value & field mask (unused bits read 0)."""
    d, t, chk = await setup(dut)
    rng = random.Random(SEED)
    errs = []
    for mr in RW_REGS:
        for pat in (0xFFFF, 0x0000, 0xA5A5, 0x5A5A, rng.getrandbits(16)):
            await d.write_reg(mr.addr, pat)
            v = await d.read1(mr.addr)
            exp = pat & mr.reg.rw_mask
            if v != exp:
                errs.append(f"{mr.name} (0x{mr.addr:02X}) wrote {h(pat)} read {h(v)} expected {h(exp)}")
        await d.write_reg(mr.addr, mr.reg.reset)
    assert not errs, "RW pattern mismatches:\n  " + "\n  ".join(errs[:40])
    chk.check()


@cocotb.test()
async def test_rw_no_aliasing(dut):
    """Distinct values in all RW registers at once, then one 256-register read:
    catches address-decode aliasing between registers."""
    d, t, chk = await setup(dut)
    for k, salt in enumerate((0x0000, 0xFFFF)):
        rng = random.Random(SEED + k)
        exp = {}
        for mr in RW_REGS:
            v = (rng.getrandbits(16) ^ salt) & 0xFFFF
            if mr.name == "RO":
                v = 0  # keep the ring oscillator off: it slows event-driven sim ~10x
            await d.write_reg(mr.addr, v)
            exp[mr.addr] = v & mr.reg.rw_mask
        got = await d.read_reg(0, 256)
        errs = [f"{R.REG_MAP[a].name}: {h(got[a])} != {h(e)}" for a, e in exp.items() if got[a] != e]
        unm = [f"0x{a:02X}: {h(got[a])}" for a in R.UNMAPPED_ADDRS if got[a] != 0]
        assert not errs and not unm, f"pass {k}: mismatches {errs[:20]} unmapped non-zero {unm[:20]}"
    await restore_resets(d)
    chk.check()


@cocotb.test()
async def test_readonly_ignore_writes(dut):
    d, t, chk = await setup(dut)
    errs = []
    for mr in RO_REGS:
        if mr.name == "TB":
            continue
        for pat in (0xFFFF, 0x5A5A):
            await d.write_reg(mr.addr, pat)
            v = await d.read1(mr.addr)
            if v != mr.reg.reset:
                errs.append(f"{mr.name} (0x{mr.addr:02X}) after write {h(pat)}: {h(v)}, expected {h(mr.reg.reset)}")
    assert not errs, "read-only registers changed by writes:\n  " + "\n  ".join(errs)

    # TB: a host write must not load it. A write + read takes ~700 clk of SPI time.
    t0 = await d.read1(R.TB)
    await d.write_reg(R.TB, (t0 + 0x8000) & 0xFFFF)
    t1 = await d.read1(R.TB)
    delta = (t1 - t0) & 0xFFFF
    assert 0 < delta < 2000, f"TB jumped from {h(t0)} to {h(t1)} after a write (delta {delta})"
    chk.check()


@cocotb.test()
async def test_tb_counts(dut):
    """TB increments once per clk (spec 1.2)."""
    d, t, chk = await setup(dut)
    t0 = await d.read1(R.TB)
    await ClockCycles(dut.clk, 1000)
    t1 = await d.read1(R.TB)
    # The two reads are identical transactions, so the sample points are 1000 clk
    # plus one transaction length apart. A 4-byte transaction at f_clk/10 is
    # 32 SCK periods = 320 clk, plus CS setup/hold/high (15 clk).
    delta = (t1 - t0) & 0xFFFF
    assert 1000 + 320 <= delta <= 1000 + 360, f"TB advanced {delta} clk, expected ~1335"
    chk.check()


@cocotb.test()
async def test_ctrl(dut):
    """CTRL: only EN [3:0] reads back; W1P bits read 0; RESTART, TB_RST work."""
    d, t, chk = await setup(dut)
    # self-loops everywhere so enabled lanes do nothing visible
    await d.write_imem(0, [i for i in range(R.IMEM_DEPTH)])  # op 0 cond 0 addr i = JMP i
    for v in (0x0005, 0x000A, 0x000F, 0x0000):
        await d.write_reg(R.CTRL, v)
        assert await d.read1(R.CTRL) == v, f"CTRL.EN wrote {h(v)}"
    await d.write_reg(R.CTRL, 0xFFFF)
    v = await d.read1(R.CTRL)
    assert v == 0x000F, f"CTRL wrote 0xFFFF read {h(v)} (expected EN only = 0x000F)"
    await d.write_reg(R.CTRL, 0)
    for bit in range(4, 16):
        await d.write_reg(R.CTRL, 1 << bit)
        v = await d.read1(R.CTRL)
        assert v == 0, f"CTRL bit {bit} (W1P/unused) reads back: {h(v)}"

    # RESTART: PC <- START, even with EN = 0 (START and PC are 5 bits, spec v1.5)
    await d.write_reg(R.LANE3_START, 0x3A)
    assert await d.read1(R.LANE3_START) == 0x1A, "START keeps only 5 bits"
    await d.write_reg(R.CTRL, 1 << (R.CTRL_RESTART_SHIFT + 3))
    pc = await d.read1(R.LANE3_PC)
    assert pc == 0x1A, f"lane 3 PC after RESTART: {h(pc)} (expected 0x001a)"
    assert await d.read1(R.LANE0_PC) & R.LANE_PC_PC_MASK == 0, "lane 0 restarted by lane 3 pulse"

    # TB_RST
    await ClockCycles(dut.clk, 3000)
    t0 = await d.read1(R.TB)
    assert t0 > 3000, f"TB {t0} before TB_RST"
    await d.write_reg(R.CTRL, R.CTRL_TB_RST_MASK)
    t1 = await d.read1(R.TB)
    # reset happens at the end of the write; the read samples ~1 transaction later
    assert t1 < 600, f"TB {t1} after TB_RST (expected < 600)"
    chk.check()


@cocotb.test()
async def test_flags_reset_and_w1c_only(dut):
    """FLAGS: writes never set bits."""
    d, t, chk = await setup(dut)
    await d.write_reg(R.FLAGS, 0xFFFF)
    assert await d.read1(R.FLAGS) == 0
    chk.check()


@cocotb.test()
async def test_instr_regs(dut):
    """INSTR_HI is RW [3:0] and held; INSTR_LO is write-only (reads 0) and triggers
    {INSTR_HI, INSTR_LO} (spec 3.2, 5.9)."""
    d, t, chk = await setup(dut)
    for lane in range(R.NLANES):
        hi = R.lane_addr(lane, "INSTR_HI")
        lo = R.lane_addr(lane, "INSTR_LO")
        x_addr = R.lane_addr(lane, "X")
        # SET (op 7): INSTR_HI = 7, written once, held for two triggers
        await d.write_reg(hi, 0xFFF7)
        assert await d.read1(hi) == 0x7, "INSTR_HI mask"
        await d.write_reg(lo, (1 << 8) | (3 + lane))   # set x, 3+lane
        await d.write_reg(lo, (2 << 8) | (20 + lane))  # set y, 20+lane
        assert await d.read1(lo) == 0, "INSTR_LO must read 0"
        assert await d.read1(hi) == 0x7, "INSTR_HI not held"
        x, y = await d.read_reg(x_addr, 2)
        assert (x, y) == (3 + lane, 20 + lane), f"lane {lane}: X={x} Y={y} after forced SETs"
        # other lanes untouched
        for other in range(lane + 1, R.NLANES):
            ox, oy = await d.read_reg(R.lane_addr(other, "X"), 2)
            assert (ox, oy) == (0, 0), f"lane {other} X/Y changed by lane {lane} forced instr"
        # writing INSTR_HI alone does not execute anything
        await d.write_reg(hi, 0x5)
        x2, y2 = await d.read_reg(x_addr, 2)
        assert (x2, y2) == (x, y)
    chk.check()
