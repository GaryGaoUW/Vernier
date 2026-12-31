# SPDX-License-Identifier: Apache-2.0
"""Host port (SPI target) tests, written from docs/spec.md v1.5 sections 1, 2, 3, 5.9, 10.

IMEM cannot be read back (READ_IMEM was removed in v1.5). IMEM contents are
checked by execution instead: vernier.trace runs lane 0 one instruction per clk
and compares the pins, every clk, with a model of the IMEM (see tools/vernier/trace.py).

Run: cd test && make COCOTB_TEST_MODULES=test_host
"""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ClockCycles, Timer
from cocotb.types import LogicArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from vernier import regs as R  # noqa: E402
from vernier import trace as T  # noqa: E402
from vernier.sim import CLK_NS, reset, setup  # noqa: E402
from vernier.transport import CocotbTransport  # noqa: E402

SEED = 0x5601


# ---------------------------------------------------------------------------
# Minimal instruction encoder for forced instructions (spec section 5).
# Written here on purpose: no dependency on the assembler.
# ---------------------------------------------------------------------------
def enc(op, args, side_delay=0):
    assert 0 <= op < 16 and 0 <= args < (1 << 11) and 0 <= side_delay < 32
    return (op << 16) | (side_delay << 11) | args


def i_pull(ifempty=0, block=0):      # op 4, [10]=1 PULL
    return enc(4, (1 << 10) | (ifempty << 9) | (block << 8))


def i_push(iffull=0, block=0):       # op 4, [10]=0 PUSH
    return enc(4, (iffull << 9) | (block << 8))


MOV_DST = {"pins": 0, "x": 1, "y": 2, "fdly": 3, "pc": 4, "isr": 5, "osr": 6}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 4, "isr": 5, "osr": 6, "tb": 7}


def i_mov(dst, src, op=0):           # op 5
    return enc(5, (MOV_DST[dst] << 8) | (op << 6) | MOV_SRC[src])


def i_set(dst, imm):                 # op 7; dst 0 PINS, 1 X, 2 Y, 4 PINDIRS
    d = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}[dst]
    return enc(7, (d << 8) | (imm & 0x1F))


def i_jmp(addr, cond=0):             # op 0
    return enc(0, (cond << 8) | (addr & 0x1F))


async def force(d, lane, instr):
    """Spec 5.9: INSTR_HI holds bits [19:16]; writing INSTR_LO triggers.
    One transaction: auto-increment from INSTR_HI to INSTR_LO."""
    await d.write_reg(R.lane_addr(lane, "INSTR_HI"), [(instr >> 16) & 0xF, instr & 0xFFFF])


# ---------------------------------------------------------------------------
def resolved(sig):
    return sig.value.is_resolvable


async def flags_and_fstat(d):
    fstat, flags = await d.read_reg(R.FSTAT, 2)
    return fstat, flags


# ===========================================================================
@cocotb.test()
async def test_reset_state(dut):
    """Spec 1.1: after reset uo_out = 0, uio_out = 0, uio_oe = 0 (and not X).
    Async assert: also checked while rst_n is low."""
    from vernier.sim import start_clock
    await start_clock(dut)
    dut.ena.value = 1
    dut.ui_in.value = 1 << 5  # CS_N high
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    for name in ("uo_out", "uio_out", "uio_oe"):
        sig = getattr(dut, name)
        assert resolved(sig), f"{name} = {sig.value} during reset (X/Z)"
        assert sig.value.to_unsigned() == 0, f"{name} = {sig.value} during reset"
    dut.rst_n.value = 1
    for cyc in range(50):
        await ClockCycles(dut.clk, 1)
        for name in ("uo_out", "uio_out", "uio_oe"):
            sig = getattr(dut, name)
            assert resolved(sig), f"{name} = {sig.value} {cyc} clk after reset (X/Z)"
            assert sig.value.to_unsigned() == 0, f"{name} = {sig.value} {cyc} clk after reset"


@cocotb.test()
async def test_id(dut):
    d, t, chk = await setup(dut)
    assert await d.read1(R.ID) == R.ID_VALUE
    # twice, to make sure the first read did not change state
    assert await d.read_reg(R.ID, 1) == [R.ID_VALUE]
    chk.check()


@cocotb.test()
async def test_imem_full_depth(dut):
    """All 32 words: one write transaction each pass, then execution from 0.
    Pass 2 writes the complement of pass 1 into every word (every side-set and
    imm bit flips, SET PINS <-> SET PINDIRS, MOV op changes)."""
    d, t, chk = await setup(dut)
    g = T.WordGen(random.Random(SEED))
    words = g.words(0, R.IMEM_DEPTH)
    for p, ws in enumerate((words, [T.complement(w) for w in words])):
        await d.write_imem(0, ws)
        await T.run(dut, d, dict(enumerate(ws)), what=f"pass {p + 1}")
    # execution starting mid-memory (START = 17) sees the same words
    await T.run(dut, d, {a: T.complement(w) for a, w in enumerate(words)}, start=17,
                what="start 17")
    chk.check()


@cocotb.test()
async def test_imem_wrap_and_mid(dut):
    """Auto-increment wraps mod IMEM_DEPTH (32); ARG is taken mod 32."""
    d, t, chk = await setup(dut)
    g = T.WordGen(random.Random(SEED + 1))
    model = {a: w for a, w in enumerate(g.words(0, R.IMEM_DEPTH))}
    await d.write_imem(0, [model[a] for a in range(R.IMEM_DEPTH)])

    def put(start, ws):
        for i, w in enumerate(ws):
            model[(start + i) % R.IMEM_DEPTH] = w

    # start mid-memory
    mid = g.words(12, 5)
    await d.write_imem(12, mid)
    put(12, mid)
    # write across the top: 30, 31, 0, 1
    wrap = g.words(30, 4)
    await d.write_imem(30, wrap)
    put(30, wrap)
    # more than IMEM_DEPTH words from 20: words 32..39 land on 20..27 again
    longw = g.words(20, 40)
    await d.write_imem(20, longw)
    put(20, longw)
    # ARG >= IMEM_DEPTH: start address is ARG mod 32 (spec 2 table)
    for arg in (0x25, 0xC9, 0x3F, 0xFE):
        ws = g.words(arg % 32, 2)
        await d.transaction(R.CMD_WRITE_IMEM, arg, b"".join(w.to_bytes(3, "big") for w in ws))
        put(arg % 32, ws)
    await T.run(dut, d, model, what="IMEM after wrap/mid writes")
    chk.check()


@cocotb.test()
async def test_imem_upper_bits(dut):
    """Bits [23:20] of each 3-byte IMEM word are ignored (spec 2 table)."""
    d, t, chk = await setup(dut)
    g = T.WordGen(random.Random(SEED + 2))
    model = dict(enumerate(g.words(0, R.IMEM_DEPTH)))
    await d.write_imem(0, [model[a] for a in range(R.IMEM_DEPTH)])
    ws = g.words(12, 3)
    data = b"".join(((top << 20) | w).to_bytes(3, "big") for top, w in zip((0xF, 0xA, 0x5), ws))
    await d.transaction(R.CMD_WRITE_IMEM, 12, data)
    model.update({12 + i: w for i, w in enumerate(ws)})
    await T.run(dut, d, model, what="IMEM after writes with bits [23:20] set")
    chk.check()


def _diff(what, exp, got):
    bad = [(i, e, g) for i, (e, g) in enumerate(zip(exp, got)) if e != g][:8]
    return f"{what}: len exp {len(exp)} got {len(got)}; first mismatches (idx, exp, got): " + \
        ", ".join(f"({i}, {e:#x}, {g:#x})" for i, e, g in bad)


@cocotb.test()
async def test_reg_autoincrement(dut):
    d, t, chk = await setup(dut)
    base = R.lane_addr(1, "CLKDIV_INT")
    vals = [0x1234, 0x00AB, 0x0FC1, 0xA5A5, 0x1FFF, 0x0755, 0x002A]  # +0..+6
    await d.write_reg(base, vals)
    got = await d.read_reg(base, len(vals))
    exp = []
    for i, v in enumerate(vals):
        exp.append(v & R.REG_MAP[base + i].reg.rw_mask)
    assert got == exp, _diff("lane1 +0..+6", exp, got)

    # read wraps 0xFF -> 0x00: [unmapped 0xFF, ID, CTRL]
    assert await d.read_reg(0xFF, 3) == [0, R.ID_VALUE, 0]

    # write wraps 0xFF -> 0x00 -> 0x01: 0xFF unmapped, ID read-only, CTRL.EN <- 5
    # (IMEM is zero-filled first so the enabled lanes run harmless JMPs.)
    await d.write_imem(0, [i_jmp(i) for i in range(R.IMEM_DEPTH)])
    await d.write_reg(0xFF, [0xFFFF, 0x0000, 0x0005])
    assert await d.read_reg(0xFF, 3) == [0, R.ID_VALUE, 0x0005]
    await d.write_reg(R.CTRL, 0)
    chk.check()


@cocotb.test()
async def test_unmapped_regs(dut):
    """Unmapped registers read 0 and ignore writes; a 256-register read matches reset values."""
    d, t, chk = await setup(dut)
    # write all-ones into every unmapped address (contiguous runs)
    runs = []
    for a in R.UNMAPPED_ADDRS:
        if runs and runs[-1][0] + runs[-1][1] == a:
            runs[-1][1] += 1
        else:
            runs.append([a, 1])
    for a, n in runs:
        await d.write_reg(a, [0xFFFF] * n)
    got = await d.read_reg(0x00, 256)
    errs = []
    for a in range(256):
        mr = R.REG_MAP.get(a)
        if mr is None:
            exp = 0
        elif mr.name == "TB":
            continue
        else:
            exp = mr.reg.reset
        if got[a] != exp:
            errs.append(f"0x{a:02X} {mr.name if mr else 'unmapped'}: {got[a]:#06x} != {exp:#06x}")
    assert not errs, "register read-all mismatches:\n  " + "\n  ".join(errs)
    chk.check()


@cocotb.test()
async def test_cs_abort(dut):
    """CS_N rising aborts at any point; partial words are discarded (spec 2)."""
    d, t, chk = await setup(dut)
    start = R.lane_addr(0, "START")
    frac = R.lane_addr(0, "CLKDIV_FRAC")
    execc = R.lane_addr(0, "EXECCTRL")

    def bits(bs, n=None):
        out = [(b >> i) & 1 for b in bs for i in range(7, -1, -1)]
        return out if n is None else out[:n]

    # register write cut after 1 data byte, after 15 data bits, after CMD+ARG only
    for nbits in (16, 24, 31):
        await t.xfer_bits(bits([R.CMD_WRITE_REG, start, 0x00, 0x2A], nbits))
        assert await d.read1(start) == 0, f"START changed by partial write ({nbits} bits)"

    # two-word write, second word partial: first applied, second not
    await t.xfer_bits(bits([R.CMD_WRITE_REG, frac, 0x00, 0xAB, 0x0F, 0xC1], 16 + 16 + 12))
    assert await d.read_reg(frac, 2) == [0x00AB, R.REG_MAP[execc].reg.reset], "partial second word"

    # IMEM write cut after 2 of 3 bytes and after 23 bits (0xFFFFF would halt the
    # lane: op 15 is illegal), and a two-word write whose second word is partial
    g = T.WordGen(random.Random(SEED + 8))
    model = dict(enumerate(g.words(0, R.IMEM_DEPTH)))
    await d.write_imem(0, [model[a] for a in range(R.IMEM_DEPTH)])
    for nbits in (16 + 16, 16 + 23):
        await t.xfer_bits(bits([R.CMD_WRITE_IMEM, 7, 0x0F, 0xFF, 0xFF], nbits))
    w7 = g.word(7)
    await t.xfer_bits(bits([R.CMD_WRITE_IMEM, 7] + list(w7.to_bytes(3, "big")) + [0x0F, 0xFF, 0xFF],
                           16 + 24 + 23))
    model[7] = w7
    await T.run(dut, d, model, what="IMEM after partial writes")

    # TXF write cut after 1 byte: nothing pushed
    await t.xfer_bits(bits([R.CMD_TXF_WRITE, 2, 0xBE, 0xEF], 24))
    fstat = await d.read1(R.FSTAT)
    assert fstat == 0x0F00, f"FSTAT {fstat:#06x} after partial TXF write"

    # abort in the middle of the CMD byte, then a normal transaction works
    await t.xfer_bits([0, 0, 0, 0, 0])
    assert await d.read1(R.ID) == R.ID_VALUE
    # read aborted mid-word: no side effect, next transaction fine
    await t.xfer_bits(bits([R.CMD_READ_REG, R.ID, 0, 0], 20))
    assert await d.read1(R.ID) == R.ID_VALUE
    chk.check()


@cocotb.test()
async def test_unknown_cmd(dut):
    """Unknown CMD: rest of transaction ignored, MISO = 0 (spec 2)."""
    d, t, chk = await setup(dut)
    model = dict(enumerate(T.WordGen(random.Random(SEED + 9)).words(0, R.IMEM_DEPTH)))
    await d.write_imem(0, [model[a] for a in range(R.IMEM_DEPTH)])
    for cmd in (0x00, 0x02, 0x08, 0x09, 0x10, 0x41, 0x81, 0xFF):
        # payload looks like WRITE_REG CTRL=0x000F and WRITE_IMEM 3
        payload = bytes([0x01, 0x03, 0x01, 0x00, 0x0F, 0x03, 0x01, 0x00, 0x0F, 0x00, 0x00, 0x00])
        rx = await t.xfer(bytes([cmd]) + payload)
        assert rx == bytes(len(rx)), f"CMD {cmd:#04x}: MISO not 0: {rx.hex()}"
        assert await d.read1(R.CTRL) == 0, f"CMD {cmd:#04x} changed CTRL"
        fstat, flags = await flags_and_fstat(d)
        assert (fstat, flags) == (0x0F00, 0), f"CMD {cmd:#04x}: FSTAT {fstat:#x} FLAGS {flags:#x}"
    # the payload's WRITE_IMEM 3 lookalike (0x0F0000 = illegal op 15) was not applied
    await T.run(dut, d, model, what="IMEM after unknown commands")
    chk.check()


@cocotb.test()
async def test_read_imem_removed(dut):
    """Spec v1.5: 0x02 (formerly READ_IMEM) is an unknown command. With every
    IMEM word non-zero, MISO stays 0 for all ARG values tried, and the
    following transactions (register read/write, IMEM write) work."""
    d, t, chk = await setup(dut)
    g = T.WordGen(random.Random(SEED + 10))
    model = dict(enumerate(g.words(0, R.IMEM_DEPTH)))
    assert all(model.values()), "IMEM words must be non-zero for this test"
    await d.write_imem(0, [model[a] for a in range(R.IMEM_DEPTH)])
    for arg in (0, 1, 17, 31, 0x45):
        rx = await d.transaction(0x02, arg, nread=3 * 8)
        assert rx == bytes(len(rx)), f"CMD 0x02 ARG {arg:#04x}: MISO not 0: {rx.hex()}"
        assert await d.read1(R.ID) == R.ID_VALUE, f"after CMD 0x02 ARG {arg:#04x}"
    # 0x02 followed by WRITE_IMEM-looking bytes: ignored
    rx = await t.xfer(bytes([0x02, 0x05]) + bytes([0x01, 0x05, 0x0F, 0xFF, 0xFF]) + bytes(6))
    assert rx == bytes(len(rx)), f"CMD 0x02: MISO not 0: {rx.hex()}"
    st = R.lane_addr(1, "START")
    await d.write_reg(st, 0x15)
    assert await d.read1(st) == 0x15
    fstat, flags = await flags_and_fstat(d)
    assert (fstat, flags) == (0x0F00, 0), f"FSTAT {fstat:#x} FLAGS {flags:#x}"
    ws = g.words(5, 2)
    await d.write_imem(5, ws)
    model.update({5: ws[0], 6: ws[1]})
    await T.run(dut, d, model, what="IMEM after CMD 0x02")
    chk.check()


@cocotb.test()
async def test_txf_overflow_and_flags_w1c(dut):
    d, t, chk = await setup(dut)
    for lane in range(R.NLANES):
        await d.txf_write(lane, [0x1000 + i for i in range(R.FIFO_DEPTH)])
        fstat, flags = await flags_and_fstat(d)
        assert fstat & R.FSTAT_TX_FULL_MASK == ((1 << (lane + 1)) - 1) << 12, f"lane {lane} TX full: FSTAT {fstat:#06x}"
        assert flags & R.FLAGS_TXOVF_MASK == ((1 << lane) - 1), f"lane {lane}: TXOVF set before overflow: {flags:#06x}"
        await d.txf_write(lane, [0xDEAD])  # 5th word: dropped, TXOVF[lane]
        fstat, flags = await flags_and_fstat(d)
        assert flags & R.FLAGS_TXOVF_MASK == ((1 << (lane + 1)) - 1), f"lane {lane}: FLAGS {flags:#06x}"
        assert flags & ~R.FLAGS_TXOVF_MASK & 0xFFFF == 0, f"other FLAGS set: {flags:#06x}"
        assert fstat & R.FSTAT_TX_EMPTY_MASK == (0xF & ~((1 << (lane + 1)) - 1)) << 8, f"FSTAT {fstat:#06x}"

    # W1C: writing 0 does nothing, writing 1 clears only that bit
    await d.write_reg(R.FLAGS, 0x0000)
    assert await d.read1(R.FLAGS) == 0x000F
    await d.write_reg(R.FLAGS, 0x0004)
    assert await d.read1(R.FLAGS) == 0x000B
    await d.write_reg(R.FLAGS, 0xFFFF)
    assert await d.read1(R.FLAGS) == 0x0000

    # FCLR lane 1 empties only lane 1's TX FIFO
    await d.write_reg(R.CTRL, 1 << (R.CTRL_FCLR_SHIFT + 1))
    fstat = await d.read1(R.FSTAT)
    assert fstat == 0xD200, f"FSTAT after FCLR lane1: {fstat:#06x} (expected 0xD200)"
    assert await d.read1(R.CTRL) == 0, "CTRL W1P bits read back non-zero"
    await d.write_reg(R.CTRL, 0xF << R.CTRL_FCLR_SHIFT)
    assert await d.read1(R.FSTAT) == 0x0F00
    chk.check()


@cocotb.test()
async def test_rxf_underflow(dut):
    d, t, chk = await setup(dut)
    for lane in range(R.NLANES):
        assert await d.rxf_read(lane, 2) == [0, 0], f"lane {lane} empty RX read not 0"
        fstat, flags = await flags_and_fstat(d)
        assert flags == ((1 << (lane + 1)) - 1) << 4, f"lane {lane}: FLAGS {flags:#06x}"
        assert fstat == 0x0F00, f"FSTAT {fstat:#06x}"
    await d.write_reg(R.FLAGS, R.FLAGS_RXUNF_MASK)
    assert await d.read1(R.FLAGS) == 0
    chk.check()


@cocotb.test()
async def test_fifo_roundtrip_forced(dut):
    """TX FIFO -> OSR -> ISR -> RX FIFO using forced instructions (spec 5.5, 5.6, 5.9)
    on each lane, with lanes disabled (CTRL.EN = 0)."""
    d, t, chk = await setup(dut)
    rng = random.Random(SEED + 7)
    for lane in range(R.NLANES):
        words = [rng.getrandbits(16) for _ in range(R.FIFO_DEPTH)]
        await d.txf_write(lane, words)
        for w in words:
            await force(d, lane, i_pull())          # OSR <- TX pop
            await force(d, lane, i_mov("isr", "osr"))
            await force(d, lane, i_push())          # RX <- ISR
        fstat = await d.read1(R.FSTAT)
        assert fstat & (1 << lane), f"lane {lane}: RX not-empty clear, FSTAT {fstat:#06x}"
        assert fstat & (1 << (4 + lane)), f"lane {lane}: RX full clear, FSTAT {fstat:#06x}"
        assert fstat & (1 << (8 + lane)), f"lane {lane}: TX not empty after 4 pulls, FSTAT {fstat:#06x}"
        # PUSH noblock while RX full: dropped (spec 5.5)
        await force(d, lane, i_set("x", 0x1F))
        await force(d, lane, i_mov("isr", "x"))
        await force(d, lane, i_push())
        got = await d.rxf_read(lane, R.FIFO_DEPTH)
        assert got == words, f"lane {lane}: RX {[hex(g) for g in got]} != {[hex(w) for w in words]}"
        fstat, flags = await flags_and_fstat(d)
        assert fstat & (0x11 << lane) == 0, f"lane {lane}: RX not empty after reading 4, FSTAT {fstat:#06x}"
        assert flags == 0, f"lane {lane}: FLAGS {flags:#06x}"

        # PULL noblock with TX empty: OSR <- X (spec 5.5); observe via MOV Y, OSR
        await force(d, lane, i_set("x", 0x15))
        await force(d, lane, i_pull())
        await force(d, lane, i_mov("y", "osr"))
        x, y = await d.read_reg(R.lane_addr(lane, "X"), 2)
        assert (x, y) == (0x15, 0x15), f"lane {lane}: X={x:#x} Y={y:#x}, expected 0x15, 0x15"
        # forced instructions do not move the PC (spec 5.9)
        pc = await d.read1(R.lane_addr(lane, "PC"))
        assert pc & R.LANE_PC_PC_MASK == 0, f"lane {lane}: PC={pc:#x} after forced non-jump instructions"
    chk.check()


@cocotb.test()
async def test_rxf_partial_read(dut):
    """Reading fewer words than the RX FIFO holds must not lose the rest.
    # SPEC-AMBIGUITY: spec 2 says "Pop happens when the word is loaded for shifting".
    # In SPI mode 0 every transaction ends with an SCK falling edge after the last
    # bit; we read that edge as NOT loading a new word (no further bit is clocked),
    # otherwise a host could never read exactly n words without popping n+1.
    """
    d, t, chk = await setup(dut)
    lane = 1
    words = [0x1111, 0x2222, 0x3333]
    await d.txf_write(lane, words)
    for _ in words:
        await force(d, lane, i_pull())
        await force(d, lane, i_mov("isr", "osr"))
        await force(d, lane, i_push())
    got = []
    for i in range(len(words)):
        got += await d.rxf_read(lane, 1)
        fstat, flags = await flags_and_fstat(d)
        exp_ne = 1 if i < len(words) - 1 else 0
        assert (fstat >> lane) & 1 == exp_ne, \
            f"after reading {i + 1} of {len(words)} words: FSTAT {fstat:#06x} (RX not-empty should be {exp_ne})"
        assert flags == 0, f"after reading {i + 1} of {len(words)} words: FLAGS {flags:#06x} (RXUNF set)"
    assert got == words, f"RX words read one at a time: {[hex(g) for g in got]}"
    chk.check()


@cocotb.test()
async def test_sck_max_rate_phases(dut):
    """f_SCK = f_clk/10 exactly, at several phase offsets of SCK vs clk."""
    d, t, chk = await setup(dut, sck_half_period_ns=5 * CLK_NS)
    rng = random.Random(SEED + 3)
    g = T.WordGen(rng)
    model = dict(enumerate(g.words(0, R.IMEM_DEPTH)))
    await d.write_imem(0, [model[a] for a in range(R.IMEM_DEPTH)])
    for off in (0, 1, 5, 7, 10, 13, 19):
        await ClockCycles(dut.clk, 1)
        if off:
            await Timer(off, unit="ns")
        a = rng.randrange(R.IMEM_DEPTH)
        words = g.words(a, 8)
        await d.write_imem(a, words)
        model.update({(a + i) % R.IMEM_DEPTH: w for i, w in enumerate(words)})
        await T.run(dut, d, model, what=f"offset {off} ns")
        v = rng.getrandbits(16)
        st = R.lane_addr(2, "SHIFTCTRL")
        await d.write_reg(st, v)
        assert await d.read1(st) == v, f"offset {off} ns: SHIFTCTRL"
    chk.check()


@cocotb.test()
async def test_sck_limit_enforced(dut):
    """The transport refuses SCK faster than f_clk/10 unless explicitly allowed."""
    try:
        CocotbTransport(dut, sck_half_period_ns=5 * CLK_NS - 1, clk_period_ns=CLK_NS)
    except Exception:
        pass
    else:
        raise AssertionError("transport accepted f_SCK > f_clk/10")
    CocotbTransport(dut, sck_half_period_ns=40, clk_period_ns=CLK_NS, enforce_limit=False)


@cocotb.test()
async def test_slow_sck(dut):
    d, t, chk = await setup(dut, sck_half_period_ns=1370)
    await d.write_reg(R.EVT, 0x00A5)
    assert await d.read_reg(R.ID, 1) == [R.ID_VALUE]
    assert await d.read1(R.EVT) == 0x00A5
    chk.check()


@cocotb.test()
async def test_back_to_back(dut):
    """Transactions separated by only 3 clk of CS_N high (and 3 clk setup/hold)."""
    d, t, chk = await setup(dut, cs_high_ns=3 * CLK_NS, cs_setup_ns=3 * CLK_NS, cs_hold_ns=3 * CLK_NS)
    rng = random.Random(SEED + 4)
    g = T.WordGen(rng)
    imem = dict(enumerate(g.words(0, R.IMEM_DEPTH)))
    await d.write_imem(0, [imem[a] for a in range(R.IMEM_DEPTH)])
    for i in range(12):
        a = R.lane_addr(i % 4, "START")
        v = rng.getrandbits(5)
        await d.write_reg(a, v)
        w = g.word(i)
        await d.write_imem(i, [w])
        imem[i] = w
        assert await d.read1(a) == v, f"iter {i}: START"
        assert await d.read1(R.ID) == R.ID_VALUE, f"iter {i}: ID"
    await T.run(dut, d, imem, what="IMEM after back-to-back writes")
    chk.check()


@cocotb.test()
async def test_reload_after_reset(dut):
    """Load, reset (simulated deselect / power loss, also mid-transaction), reload."""
    d, t, chk = await setup(dut)
    rng = random.Random(SEED + 5)
    g = T.WordGen(rng)

    def image(words, regs):
        return {"imem": [{"addr": a, "word": w} for a, w in enumerate(words)],
                "regs": [{"addr": a, "value": v} for a, v in regs], "enable_mask": 0}

    w1 = g.words(0, R.IMEM_DEPTH)
    regs1 = [(R.LANE0_CLKDIV_INT, 0x0042), (R.LANE0_START, 0x11), (R.TDC1_WINDOW, 0x0123),
             (R.OWNER_HI, 0xE4E4)]
    await d.load(image(w1, regs1))
    for a, v in regs1:
        assert await d.read1(a) == v, f"reg 0x{a:02X} after first load"
    await T.run(dut, d, dict(enumerate(w1)), what="IMEM after first load")

    # reset in the middle of a transaction (CS_N low, a few bits clocked)
    from vernier.transport import CSN_BIT, SCK_BIT
    cur = LogicArray(dut.ui_in.value)
    cur[CSN_BIT] = 0
    dut.ui_in.value = cur
    await Timer(200, unit="ns")
    for _ in range(5):
        cur[SCK_BIT] = 1
        dut.ui_in.value = cur
        await Timer(100, unit="ns")
        cur[SCK_BIT] = 0
        dut.ui_in.value = cur
        await Timer(100, unit="ns")
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    await reset(dut)  # drives CS_N high while in reset, then releases

    for a, _ in regs1:
        exp = R.REG_MAP[a].reg.reset
        assert await d.read1(a) == exp, f"reg 0x{a:02X} not reset"
    fstat, flags = await flags_and_fstat(d)
    assert (fstat, flags) == (0x0F00, 0)

    w2 = [T.complement(w) for w in w1]  # every word differs from the first load
    regs2 = [(R.LANE3_EXECCTRL, 0x8FC5), (R.FDLY, 0x8123)]
    await d.load(image(w2, regs2))
    for a, v in regs2:
        assert await d.read1(a) == v, f"reg 0x{a:02X} after reload"
    await T.run(dut, d, dict(enumerate(w2)), what="IMEM after reload")
    chk.check()


@cocotb.test()
async def test_load_runs_program(dut):
    """Loader order (spec 10.2): RESTART then EN. Program on lane 2 from START=4:
    set x,7 ; set y,9 ; jmp self. After load: X=7, Y=9, PC=6, EN=lane 2."""
    d, t, chk = await setup(dut)
    await d.write_imem(0, [i_jmp(0)] * R.IMEM_DEPTH)
    img = {"imem": [{"addr": 4, "word": i_set("x", 7)}, {"addr": 5, "word": i_set("y", 9)},
                    {"addr": 6, "word": i_jmp(6)}],
           "regs": [{"addr": R.LANE2_START, "value": 4}], "enable_mask": 0b0100}
    await d.load(img)
    await ClockCycles(dut.clk, 20)
    assert await d.read1(R.CTRL) == 0b0100
    x, y = await d.read_reg(R.LANE2_X, 2)
    pc = await d.read1(R.LANE2_PC)
    assert (x, y) == (7, 9), f"lane 2 X={x} Y={y}"
    assert pc & R.LANE_PC_PC_MASK == 6, f"lane 2 PC={pc:#x}"
    assert pc & (R.LANE_PC_HALTED_MASK) == 0
    await d.write_reg(R.CTRL, 0)
    chk.check()


@cocotb.test()
async def test_tdc_snapshot_static(dut):
    """TDC_SNAPSHOT returns 48 bytes, then 0s. With a static input on ui_in[0]
    (SRC=0, EN=1) every stage-2 tap shows that level."""
    d, t, chk = await setup(dut)

    async def set_p0(v):
        cur = LogicArray(dut.ui_in.value)
        cur[0] = v
        dut.ui_in.value = cur
        await ClockCycles(dut.clk, 50)

    for ch in range(R.NTDC):
        await d.write_reg(R.tdc_addr(ch, "TCTRL"), 0x0700 | R.TDC_TCTRL_EN_MASK | 0)  # SRC=0
        for level in (1, 0):
            await set_p0(level)
            raw = await d.tdc_snapshot_bytes(ch, 50)
            assert raw[:48] == bytes([0xFF * level]) * 48, f"ch{ch} level {level}: {raw[:48].hex()}"
            assert raw[48:] == bytes(2), f"ch{ch}: bytes after 48th not 0: {raw[48:].hex()}"
        await d.write_reg(R.tdc_addr(ch, "TCTRL"), 0x0700)
    chk.check()
