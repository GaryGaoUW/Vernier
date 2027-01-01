# SPDX-License-Identifier: Apache-2.0
"""End-to-end SPI controller tests (V3): programs/spi_master.vasm (CPHA=0)
and programs/spi_master_cpha1.vasm (CPHA=1), lane 2; SCK=P1, MOSI=P2, CS=P3
on uo_out, MISO=P9=uio[1]; against the independent SpiTarget model
(test/models/spi.py) in the matching mode.

Mode 0 is spi_master.vasm as written; mode 2 (CPOL=1, CPHA=0) is a copy of
that source with every side-set value inverted (SCK idle high), assembled
inside the test. Modes 1 and 3 are spi_master_cpha1.vasm with CPOL=0 / 1.
The target checks MOSI setup/hold against its sample edge (also when MOSI
changes together with the shift edge, as in CPHA=1) and CS lead/lag.

Run: cd test && make COCOTB_TEST_MODULES=test_proto_spi SIM_BUILD=sim_build/v3
"""

import random
import re

import cocotb

from models.pins import SignalBit, UioBus, UioPushPull
from models.spi import SpiTarget
from proto_common import (EdgeRecorder, assemble, bringup, lane_clkdiv, now_ns, read_program,
                          wait_ns)

SEED = 0x5B1
LANE = 2
SCK, MOSI, CS = 1, 2, 3     # uo_out bits
MISO_UIO = 1                # uio[1] = P9

T_SETUP_NS = 40.0           # demanded of the controller by the target model
T_HOLD_NS = 40.0
T_LEAD_NS = 40.0            # CS assertion -> first SCK edge
T_LAG_NS = 40.0             # last SCK edge -> CS deassertion


def mode2_source():
    """programs/spi_master.vasm with all side-set values inverted."""
    src = read_program("spi_master")
    return re.sub(r"\bside ([01])\b", lambda m: f"side {1 - int(m.group(1))}", src)


async def run_spi(dut, host, target, lane, data, miso, timeout_ns, preload=True):
    """Push data bytes (as byte << 8), keep TX fed / RX drained (each pop gated
    by FSTAT RX-not-empty). Returns the RX words.
    ``preload``: fill the TX FIFO with the first 4 words while all lanes are
    disabled (the lane is stalled at `pull` with CS high), so the first 4
    frames run back-to-back. Not usable when other lanes must keep running."""
    target.queue_tx(miso)
    got = []
    sent = 0
    if preload:
        k = min(4, len(data))
        await host.write_reg(0x01, 0)
        await host.txf_write(lane, [b << 8 for b in data[:k]])
        await host.write_reg(0x01, 1 << lane)
        sent = k
    t_limit = now_ns() + timeout_ns
    while len(got) < len(data):
        assert now_ns() < t_limit, f"SPI timeout: {len(got)}/{len(data)} words"
        fstat = await host.read1(0x02)
        if host.rx_full(fstat, lane):
            got += await host.rxf_read(lane, 4)
        elif host.rx_not_empty(fstat, lane):
            got += await host.rxf_read(lane, 1)
        if sent < len(data) and host.tx_empty(fstat, lane):
            # burst of up to 4 words: the lane runs frames back-to-back from the FIFO
            k = min(4, len(data) - sent)
            await host.txf_write(lane, [b << 8 for b in data[sent:sent + k]])
            sent += k
    return got


def check_sck(rec_sck, clkdiv, cpol, frames):
    """Within each CS frame: 8 SCK pulses (leading edge to trailing edge),
    period 4 ticks, 2 ticks each level (both programs). Returns SCK frequency
    in Hz."""
    tick = clkdiv * 20.0
    lead = rec_sck.rise if cpol == 0 else rec_sck.fall
    trail = rec_sck.fall if cpol == 0 else rec_sck.rise
    periods = []
    for tr in frames:
        t0, t1 = tr.t_start_ps / 1000, tr.t_end_ps / 1000
        le = [t for t in lead if t0 < t < t1]
        te = [t for t in trail if t0 < t < t1]
        assert len(le) == 8 and len(te) == 8, f"frame @{t0} ns: {len(le)} leading / {len(te)} trailing SCK edges"
        for a, b in zip(le, te):
            assert abs((b - a) - 2 * tick) < 1e-6, f"SCK active-phase width {b - a} ns, expected {2 * tick}"
        for a, b in zip(le, le[1:]):
            periods.append(b - a)
    assert all(abs(p - 4 * tick) < 1e-6 for p in periods), f"SCK periods {sorted(set(periods))} ns, expected {4 * tick}"
    return 1e9 / (4 * tick)


async def spi_case(dut, rng, mode, clkdiv, n, target_mode=None):
    """``target_mode``: run the target model in another mode than the program
    (non-vacuity check: must fail)."""
    host = await bringup(dut)
    bus = UioBus.get(dut)
    bus.release_all()
    await bus.clear_contention()
    cpol, cpha = mode >> 1, mode & 1
    if mode == 0:
        img = assemble("spi_master", {"CLKDIV": clkdiv})
    elif mode == 2:
        img = assemble("spi_master_mode2", {"CLKDIV": clkdiv}, source=mode2_source())
    else:
        img = assemble("spi_master_cpha1", {"CLKDIV": clkdiv, "CPOL": cpol})
    rec = EdgeRecorder(SignalBit(dut.uo_out, SCK))
    await host.load(img)
    await wait_ns(20 * 8 * clkdiv)   # lane's first instruction drives CS high / SCK idle
    assert str(dut.uo_out.value[CS]) == "1", "CS not idle high after load"
    assert str(dut.uo_out.value[SCK]) == str(cpol), "SCK not at idle level after load"
    tm = mode if target_mode is None else target_mode
    target = SpiTarget(SignalBit(dut.uo_out, SCK), SignalBit(dut.uo_out, CS),
                       mosi=SignalBit(dut.uo_out, MOSI), miso=UioPushPull(dut, MISO_UIO),
                       cpol=tm >> 1, cpha=tm & 1, t_setup_ns=T_SETUP_NS, t_hold_ns=T_HOLD_NS,
                       t_lead_ns=T_LEAD_NS, t_lag_ns=T_LAG_NS).start()
    data = [rng.randrange(256) for _ in range(n)]
    miso = [rng.randrange(256) for _ in range(n)]
    data[:2], miso[:2] = [0x00, 0xFF], [0xFF, 0x00]
    got = await run_spi(dut, host, target, LANE, data, miso, timeout_ns=n * 40_000 + 100_000)
    await wait_ns(4 * 20 * clkdiv * 4)
    target.stop()
    rec.stop()
    tag = f"mode {mode} clkdiv {clkdiv}"
    assert not target.errors, f"{tag}: SpiTarget errors:\n  " + "\n  ".join(target.errors[:20])
    trs = target.transactions
    assert len(trs) == n, f"{tag}: {len(trs)} CS frames, expected {n} (one per byte)"
    assert all(t.bits == 8 for t in trs), f"{tag}: frame bit counts {[t.bits for t in trs]}"
    assert [t.mosi[0] for t in trs] == data, f"{tag}: MOSI at target {[hex(t.mosi[0]) for t in trs]} != {[hex(b) for b in data]}"
    assert [t.miso[0] for t in trs] == miso
    assert got == miso, f"{tag}: RX words {[hex(w) for w in got]} != MISO bytes {[hex(b) for b in miso]}"
    assert img["regs"] and lane_clkdiv(img, LANE) == clkdiv
    f_sck = check_sck(rec, clkdiv, cpol, trs)
    gaps = [(b.t_start_ps - a.t_end_ps) / 1000 for a, b in zip(trs, trs[1:])]
    # back-to-back frames from the FIFO: CS high for 2 ticks (set pins 1; pull)
    assert min(gaps) >= 2 * 20 * clkdiv - 1e-6, f"{tag}: CS high only {min(gaps)} ns between frames"
    assert all(abs(g - 2 * 20 * clkdiv) < 1e-6 for g in gaps[:3]), f"{tag}: first burst not back-to-back: {gaps[:3]}"
    assert str(dut.uo_out.value[CS]) == "1", f"{tag}: CS not high at the end"
    assert bus.contention_seen() == 0, f"{tag}: uio contention 0x{bus.contention_seen():02X}"
    assert await host.rx_empty(LANE)
    await host.check_flags_clean(f"{tag}: ")
    dut._log.info(f"SPI {tag}: {n} bytes full duplex ok, f_SCK = {f_sck / 1e6:.3f} MHz, "
                  f"min CS-high time {min(gaps):.0f} ns")


@cocotb.test()
async def test_spi_mode0(dut):
    """Mode 0, CLKDIV 4 (program default) and 2 (the minimum the program
    allows, MISO synchroniser) and 10: random bytes full duplex, per-byte CS,
    MOSI/MISO values, SCK frequency and duty, target setup/hold checks."""
    rng = random.Random(SEED)
    for clkdiv, n in ((4, 16), (2, 16), (10, 6)):
        await spi_case(dut, rng, 0, clkdiv, n)


@cocotb.test()
async def test_spi_mode2(dut):
    """Mode 2 (CPOL=1, CPHA=0): program copy with inverted side-set values."""
    rng = random.Random(SEED + 1)
    await spi_case(dut, rng, 2, 4, 12)


@cocotb.test()
async def test_spi_mode1(dut):
    """Mode 1 (CPOL=0, CPHA=1), programs/spi_master_cpha1.vasm: CLKDIV 4, 2
    (minimum) and 10; same checks as mode 0 with the target sampling MOSI on
    the trailing edge and shifting MISO on the leading edge."""
    rng = random.Random(SEED + 2)
    for clkdiv, n in ((4, 16), (2, 16), (10, 6)):
        await spi_case(dut, rng, 1, clkdiv, n)


@cocotb.test()
async def test_spi_mode3(dut):
    """Mode 3 (CPOL=1, CPHA=1): spi_master_cpha1.vasm with CPOL=1."""
    rng = random.Random(SEED + 3)
    for clkdiv, n in ((4, 12), (2, 12)):
        await spi_case(dut, rng, 3, clkdiv, n)


@cocotb.test()
async def test_spi_phase_mismatch_detected(dut):
    """Non-vacuity: each program against a target in the other phase (CPHA=0
    program vs mode-1 target and the reverse) must fail the checks."""
    for prog_mode, target_mode in ((0, 1), (1, 0)):
        try:
            await spi_case(dut, random.Random(SEED + 4), prog_mode, 4, 4, target_mode=target_mode)
        except AssertionError as e:
            dut._log.info(f"program mode {prog_mode} vs target mode {target_mode}: detected: "
                          f"{str(e).splitlines()[0][:160]}")
        else:
            raise AssertionError(f"program mode {prog_mode} passed against a mode {target_mode} target")
