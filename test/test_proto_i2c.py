# SPDX-License-Identifier: Apache-2.0
"""End-to-end I2C controller tests (V3): programs/i2c_master.vasm (lane 3,
open drain, SDA=P8=uio[0], SCL=P9=uio[1]) against the independent I2cTarget
model (test/models/i2c.py, NXP UM10204 standard-mode timing) on the pull-up
bus of test/tb.v (uio_bus_model).

Host command words (from programs/i2c_master.vasm):
  START 0x0000, STOP 0x4000, WRITE 0x8000 | byte << 6  -> pushes ACK bit (0 = ACK)
  READ 0xC000 | ack << 13                             -> pushes byte in [7:0]

Run: cd test && make COCOTB_TEST_MODULES=test_proto_i2c SIM_BUILD=sim_build/v3
"""

import random

import cocotb

from cocotb.triggers import First, ReadOnly

from models.i2c import I2cTarget
from models.pins import SignalBit, UioBus
from proto_common import EdgeRecorder, assemble, bringup, now_ns, wait_ns

SEED = 0x12C
LANE = 3
ADDR = 0x50

START, STOP = 0x0000, 0x4000


def WR(b):
    return 0x8000 | ((b & 0xFF) << 6)


def RD(ack):
    return 0xC000 | ((1 if ack else 0) << 13)


def n_responses(cmds):
    return sum(1 for c in cmds if c & 0x8000)


async def i2c_run(host, lane, cmds, timeout_ns=None):
    """Feed command words (bursts of up to 4 when the TX FIFO is empty) and
    collect one RX word per WRITE/READ command (each pop gated by FSTAT)."""
    need = n_responses(cmds)
    if timeout_ns is None:
        timeout_ns = len(cmds) * 150_000 + 200_000
    t_limit = now_ns() + timeout_ns
    got = []
    sent = 0
    while len(got) < need or sent < len(cmds):
        assert now_ns() < t_limit, f"I2C timeout: sent {sent}/{len(cmds)} cmds, got {len(got)}/{need} responses"
        fstat = await host.read1(0x02)
        busy = False
        if host.rx_full(fstat, lane):
            got += await host.rxf_read(lane, 4)
            busy = True
        elif host.rx_not_empty(fstat, lane):
            got += await host.rxf_read(lane, 1)
            busy = True
        if sent < len(cmds) and host.tx_empty(fstat, lane):
            k = min(4, len(cmds) - sent)
            await host.txf_write(lane, cmds[sent:sent + k])
            sent += k
            busy = True
        if not busy:
            await wait_ns(5000)
    return got


def write_cmds(addr, reg, data):
    return [START, WR(addr << 1), WR(reg)] + [WR(b) for b in data] + [STOP]


def read_cmds(addr, reg, n):
    """Register read with repeated START; ACK all bytes but the last (NACK)."""
    return ([START, WR(addr << 1), WR(reg), START, WR((addr << 1) | 1)]
            + [RD(i < n - 1) for i in range(n)] + [STOP])


class OpenDrainMonitor:
    """The DUT must only ever pull the I2C pins low: uio_oe=1 with uio_out=1
    on SDA/SCL is a push-pull high (a protocol error even without contention)."""

    def __init__(self, dut, pins):
        self.dut = dut
        self.mask = sum(1 << p for p in pins)
        self.errors = []
        self._t = cocotb.start_soon(self._run())

    def _check(self):
        oe, out = self.dut.uio_oe.value, self.dut.uio_out.value
        if not (oe.is_resolvable and out.is_resolvable):
            self.errors.append(f"{now_ns():.0f} ns: uio_oe/uio_out not resolvable ({oe}/{out})")
            return
        if int(oe) & int(out) & self.mask:
            self.errors.append(f"{now_ns():.0f} ns: drives high (oe={oe}, out={out})")

    async def _run(self):
        self._check()
        while True:
            await First(self.dut.uio_oe.value_change, self.dut.uio_out.value_change)
            await ReadOnly()
            self._check()

    def stop(self):
        self._t.cancel()


async def i2c_setup(dut, sda=8, **target_kw):
    host = await bringup(dut)
    bus = UioBus.get(dut)
    bus.release_all()
    await bus.clear_contention()
    target = I2cTarget(dut, scl_pin=sda - 8 + 1, sda_pin=sda - 8, address=ADDR, **target_kw).start()
    odm = OpenDrainMonitor(dut, (sda - 8, sda - 8 + 1))
    scl = EdgeRecorder(SignalBit(dut.uio_bus, sda - 8 + 1))
    img = assemble("i2c_master", {"SDA": sda} if sda != 8 else None)
    await host.load(img)
    return host, bus, target, odm, scl


async def i2c_finish(dut, host, bus, target, odm, scl, tag):
    await wait_ns(50_000)
    odm.stop()
    scl.stop()
    target.stop()
    assert not target.errors, f"{tag}: I2cTarget errors:\n  " + "\n  ".join(target.errors[:20])
    assert not odm.errors, f"{tag}: open-drain violations:\n  " + "\n  ".join(odm.errors[:20])
    assert bus.contention_seen() == 0, f"{tag}: uio contention 0x{bus.contention_seen():02X}"
    assert await host.rx_empty(LANE), f"{tag}: extra RX words"
    await host.check_flags_clean(f"{tag}: ")
    periods = [b - a for a, b in zip(scl.rise, scl.rise[1:]) if b - a < 20_000]
    return 1e9 / min(periods) if periods else None


@cocotb.test()
async def test_i2c_write_then_read(dut):
    """Register write (pointer + 4 bytes), then register read with repeated
    START (ACK, ACK, ACK, NACK), standard-mode timing checked by the model."""
    rng = random.Random(SEED)
    host, bus, target, odm, scl = await i2c_setup(dut)
    data = [rng.randrange(256) for _ in range(4)]
    acks = await i2c_run(host, LANE, write_cmds(ADDR, 0x10, data))
    assert acks == [0] * 6, f"write: ACK words {acks} (0 = ACK expected for address, pointer, 4 data)"
    assert list(target.regs[0x10:0x14]) == data, f"target regs {list(target.regs[0x10:0x14])} != {data}"

    # make the target content distinct from what the host wrote
    target.regs[0x13] ^= 0xFF
    expect = list(target.regs[0x10:0x14])
    resp = await i2c_run(host, LANE, read_cmds(ADDR, 0x10, 4))
    assert resp[:3] == [0, 0, 0], f"read: ACK words {resp[:3]}"
    got = [w & 0xFF for w in resp[3:]]
    assert got == expect, f"read back {[hex(b) for b in got]} != {[hex(b) for b in expect]}"
    assert all(w >> 8 == 0 for w in resp[3:]), [hex(w) for w in resp]
    f = await i2c_finish(dut, host, bus, target, odm, scl, "write/read")

    kinds = [e[0] for e in target.events]
    assert kinds == ["S", "P", "S", "Sr", "P"], f"bus conditions {kinds}"
    trs = target.transactions
    assert [(t.address, t.rw, t.acked, t.ended_by) for t in trs] == [
        (ADDR, 0, True, "stop"), (ADDR, 0, True, "sr"), (ADDR, 1, True, "stop")], trs
    assert trs[0].data == [0x10] + data and trs[1].data == [0x10] and trs[2].data == expect
    dut._log.info(f"I2C write/read ok, max f_SCL = {f / 1e3:.1f} kHz")


@cocotb.test()
async def test_i2c_nack(dut):
    """Wrong address -> NACK reported, target ignores the transfer; then a
    target that NACKs the 2nd data byte -> NACK reported for that byte."""
    host, bus, target, odm, scl = await i2c_setup(dut, nack_data_after=1)
    before = bytes(target.regs)
    resp = await i2c_run(host, LANE, [START, WR(0x23 << 1), STOP])
    assert resp == [1], f"wrong address: ACK word {resp}, expected [1] (NACK)"
    resp = await i2c_run(host, LANE, [START, WR(0x23 << 1), WR(0x00), STOP])
    assert resp == [1, 1], f"wrong address + data: {resp}"
    assert bytes(target.regs) == before
    resp = await i2c_run(host, LANE, write_cmds(ADDR, 0x20, [0x11, 0x22, 0x33]))
    # address, pointer, data0 ACK; data1 (2nd data byte) NACK (nack_data_after=1);
    # the target then ignores the rest of the transfer, so data2 reads NACK too
    assert resp == [0, 0, 0, 1, 1], f"ACK words {resp}, expected [0, 0, 0, 1, 1]"
    assert target.regs[0x20] == 0x11 and target.regs[0x22] == 0  # data2 ignored
    await i2c_finish(dut, host, bus, target, odm, scl, "nack")
    trs = target.transactions
    assert [(t.address, t.acked) for t in trs] == [(0x23, False), (0x23, False), (ADDR, True)], trs


@cocotb.test()
async def test_i2c_clock_stretching(dut):
    """Target holds SCL low 25 us after every ACK clock, then after every
    clock: the controller waits (wait 1 pin), data and timing still correct."""
    rng = random.Random(SEED + 2)
    for mode in ("ack", "bit"):
        host, bus, target, odm, scl = await i2c_setup(dut, stretch_ns=25_000, stretch_on=mode)
        data = [rng.randrange(256) for _ in range(2)]
        acks = await i2c_run(host, LANE, write_cmds(ADDR, 0x40, data), timeout_ns=3_000_000)
        assert acks == [0] * 4, acks
        resp = await i2c_run(host, LANE, read_cmds(ADDR, 0x40, 2), timeout_ns=3_000_000)
        assert resp[:3] == [0, 0, 0]
        got = [w & 0xFF for w in resp[3:]]
        assert got == data, f"stretch={mode}: read {got} != {data}"
        await i2c_finish(dut, host, bus, target, odm, scl, f"stretch={mode}")
        assert target.stretches >= (6 if mode == "ack" else 40), f"stretch={mode}: only {target.stretches} stretches"
        dut._log.info(f"I2C clock stretching ({mode}): {target.stretches} stretches, data ok")


@cocotb.test()
async def test_i2c_random_registers(dut):
    """Random pointer / length writes and reads, checked against a Python copy."""
    rng = random.Random(SEED + 3)
    host, bus, target, odm, scl = await i2c_setup(dut)
    shadow = bytearray(256)
    for _ in range(3):
        reg = rng.randrange(250)
        n = rng.randrange(1, 4)
        data = [rng.randrange(256) for _ in range(n)]
        acks = await i2c_run(host, LANE, write_cmds(ADDR, reg, data))
        assert acks == [0] * (2 + n), acks
        shadow[reg:reg + n] = bytes(data)
        r0 = max(0, reg - 1)
        resp = await i2c_run(host, LANE, read_cmds(ADDR, r0, n + 1))
        got = [w & 0xFF for w in resp[3:]]
        assert got == list(shadow[r0:r0 + n + 1]), f"reg {r0}: {got} != {list(shadow[r0:r0 + n + 1])}"
    await i2c_finish(dut, host, bus, target, odm, scl, "random")
