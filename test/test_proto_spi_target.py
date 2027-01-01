# SPDX-License-Identifier: Apache-2.0
"""End-to-end SPI target tests: programs/spi_target.vasm (lane 0, TDC
channel 0 on CS_N) against the independent SpiController model
(test/models/spi_ctrl.py, mode 0) on the uio pins:
    SCK = P8 (uio[0]), MOSI = P9 (uio[1]), CS_N = P10 (uio[2]) controller -> DUT
    MISO = P11 (uio[3]) DUT -> controller, driven only while CS_N is low.

Host side (from the header of programs/spi_target.vasm): one TX word per
MISO byte (byte << 8), queued before the frame; one RX word per complete
MOSI byte (byte in [7:0]).

Run: cd test && make COCOTB_TEST_MODULES=test_proto_spi_target SIM_BUILD=sim_build/st
"""

from __future__ import annotations

import random

import cocotb
from cocotb.triggers import First, ReadOnly

from models.pins import UioBus
from models.spi_ctrl import SpiController
from proto_common import assemble, bringup, now_ns, wait_ns

LANE = 0
SCK, MOSI, CS, MISO = 0, 1, 2, 3     # uio bits


class MisoEnableMonitor:
    """uio_oe: only MISO may be enabled, and only while CS_N is low (MISO
    must be released <= 300 ns after CS_N rises: TDC latency + poll loop).
    That MISO is driven in time after CS_N falls is covered by the
    controller's setup check on the first bit."""

    def __init__(self, dut, allowed=1 << MISO):
        self.dut = dut
        self.allowed = allowed       # uio_oe bits other programs may set (concurrency test)
        self.errors = []
        self.cs_t = {"0": 0.0, "1": 0.0}
        self._t = cocotb.start_soon(self._run())

    async def _run(self):
        last_cs = None
        while True:
            await First(self.dut.uio_oe.value_change, self.dut.uio_bus.value_change)
            await ReadOnly()
            oe = self.dut.uio_oe.value
            cs = str(self.dut.uio_bus.value[CS])
            if cs != last_cs:
                self.cs_t[cs] = now_ns()
                last_cs = cs
            if not oe.is_resolvable:
                self.errors.append(f"{now_ns():.0f} ns: uio_oe={oe}")
                continue
            v = int(oe)
            if v & ~self.allowed & ~(1 << MISO):
                self.errors.append(f"{now_ns():.0f} ns: uio_oe={v:08b} (allowed {self.allowed:08b})")
            if v & (1 << MISO) and cs == "1" and now_ns() - self.cs_t["1"] > 300:
                self.errors.append(f"{now_ns():.0f} ns: MISO driven while CS_N high")

    def stop(self):
        self._t.cancel()


async def st_setup(dut, half_ns=200.0, **kw):
    host = await bringup(dut)
    bus = UioBus.get(dut)
    bus.release_all()
    ctrl = SpiController(dut, SCK, MOSI, CS, MISO, half_ns=half_ns, **kw).start()
    await bus.clear_contention()
    mon = MisoEnableMonitor(dut)
    await host.load(assemble("spi_target"))
    await wait_ns(1000)
    return host, bus, ctrl, mon


async def frame(host, ctrl, miso_bytes, mosi_bytes, bits=None):
    if miso_bytes:
        await host.txf_write(LANE, [b << 8 for b in miso_bytes])
    got = await ctrl.transfer(mosi_bytes, bits)
    await wait_ns(500)
    n = (8 * len(mosi_bytes) if bits is None else bits) // 8
    rx = await host.rxf_read(LANE, n) if n else []
    return got, rx


async def st_finish(host, bus, ctrl, mon, tag):
    ctrl.stop()
    mon.stop()
    assert not ctrl.errors, f"{tag}: SpiController errors:\n  " + "\n  ".join(ctrl.errors[:20])
    assert not mon.errors, f"{tag}: uio_oe errors:\n  " + "\n  ".join(mon.errors[:10])
    assert bus.contention_seen() == 0, f"{tag}: contention 0x{bus.contention_seen():02X}"
    assert await host.rx_empty(LANE), f"{tag}: extra RX words"
    await host.check_flags_clean(f"{tag}: ")


@cocotb.test()
async def test_spi_target_full_duplex(dut):
    """Random frames of 1..4 bytes, full duplex, at 2.5 MHz and 3.125 MHz
    (MISO setup 10 ns / hold 5 ns at the controller)."""
    for half in (200.0, 160.0):
        rng = random.Random(int(half))
        host, bus, ctrl, mon = await st_setup(dut, half)
        nb = 0
        for _ in range(8):
            n = rng.randrange(1, 5)
            tx = [rng.randrange(256) for _ in range(n)]
            rx = [rng.randrange(256) for _ in range(n)]
            got, words = await frame(host, ctrl, tx, rx)
            assert got == tx, f"f={ctrl.f_sck_hz / 1e6:.3f} MHz: MISO {got} != TX {tx}"
            assert words == rx, f"f={ctrl.f_sck_hz / 1e6:.3f} MHz: RX {words} != MOSI {rx}"
            nb += n
        await st_finish(host, bus, ctrl, mon, f"{ctrl.f_sck_hz / 1e6:.3f} MHz")
        d = ctrl.miso_delays_ps
        dut._log.info(f"SPI target {nb} bytes full duplex ok at {ctrl.f_sck_hz / 1e6:.3f} MHz; "
                      f"MISO changes {min(d) / 1000:.0f}..{max(d) / 1000:.0f} ns after SCK/CS_N falls")


@cocotb.test()
async def test_spi_target_cs_abort(dut):
    """CS_N deasserted after 3 bits of the 2nd byte: byte 1 is received, the
    partial byte is not pushed, its TX byte is dropped; the next frame is byte
    aligned and starts with a fresh TX word (the 3 partial bits appear in
    bits [15:8] of the next RX word)."""
    host, bus, ctrl, mon = await st_setup(dut)
    got, rx = await frame(host, ctrl, [0xA5, 0x3C], [0x81, 0xDF], bits=11)
    assert got == [0xA5, 0b001] and rx == [0x81], (got, rx)
    assert await host.rx_empty(LANE)
    fstat = await host.read1(0x02)
    assert host.tx_empty(fstat, LANE), "aborted byte's TX word still queued"
    for k in (1, 7):   # abort after 1 and 7 bits too
        got, rx = await frame(host, ctrl, [0x5A, 0x77], [0xF0, 0xFF], bits=8 + k)
        assert got[0] == 0x5A and rx[0] & 0xFF == 0xF0, (k, got, rx)
    got, rx = await frame(host, ctrl, [0x12], [0x34])
    assert got == [0x12] and rx == [(0x7F << 8) | 0x34], (got, [hex(w) for w in rx])
    await st_finish(host, bus, ctrl, mon, "abort")


@cocotb.test()
async def test_spi_target_underrun_overflow(dut):
    """TX FIFO empty -> MISO sends 0x00 (the lane never stalls); a 6-byte
    frame with nobody reading RX keeps the first 4 bytes (RX FIFO depth) and
    drops the rest; the next frame is still in step."""
    rng = random.Random(9)
    host, bus, ctrl, mon = await st_setup(dut)
    mosi = [rng.randrange(256) for _ in range(6)]
    got = await ctrl.transfer(mosi)
    assert got == [0] * 6, got
    await wait_ns(500)
    assert await host.rxf_read(LANE, 4) == mosi[:4]
    got, rx = await frame(host, ctrl, [0xC3], [0x3C])
    assert got == [0xC3] and rx == [0x3C], (got, rx)
    await st_finish(host, bus, ctrl, mon, "underrun/overflow")


@cocotb.test()
async def test_spi_target_too_fast(dut):
    """Above the documented limit (MISO valid <= 140 ns after SCK falls at a
    byte boundary): at 4.17 MHz (120 ns half period) the first bit of the 2nd
    byte changes after the controller's sampling edge, so the controller
    reads a wrong byte (or reports a setup/hold violation). Shows that the
    limit is the lane's, not a margin of the model."""
    host, bus, ctrl, mon = await st_setup(dut, 120.0)
    await host.txf_write(LANE, [0x55 << 8, 0x55 << 8])   # MISO 1 -> 0 at the byte boundary
    got = await ctrl.transfer([0x00, 0x00])
    ctrl.stop()
    mon.stop()
    await wait_ns(100)       # let the cancelled monitors finish before the test ends
    d = ctrl.miso_delays_ps
    assert got != [0x55, 0x55] or ctrl.errors, "expected a failure above the max f_SCK"
    dut._log.info(f"4.17 MHz: MISO read {[hex(b) for b in got]} (sent 0x55, 0x55), "
                  f"{len(ctrl.errors)} timing errors; MISO delay up to {max(d) / 1000:.0f} ns")
