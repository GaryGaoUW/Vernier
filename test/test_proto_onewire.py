# SPDX-License-Identifier: Apache-2.0
"""End-to-end 1-Wire master tests: programs/onewire_master.vasm (lane 3, open
drain on DQ = P12 = uio[4]) against the independent OneWireSlave model
(test/models/onewire.py, DS18B20 datasheet timing) on the pull-up bus of
test/tb.v.

Host side (from the header of programs/onewire_master.vasm): every 1-Wire
operation is a list of time slots (p0, p1, p2); 5 slots per TX word; one RX
word per TX word with the 5 samples in bits [15:11].

Run: cd test && make COCOTB_TEST_MODULES=test_proto_onewire SIM_BUILD=sim_build/ow
"""

from __future__ import annotations

import random
from typing import List, Tuple

import cocotb
from cocotb.triggers import First, ReadOnly

from models.onewire import OneWireSlave, make_rom
from models.pins import UioBus
from proto_common import assemble, bringup, now_ns, wait_ns

LANE = 3
DQ = 12                      # P12 = uio[4]
PIN = DQ - 8
SLOT_NS = 68_000

Slot = Tuple[int, int, int]
W1: Slot = (1, 0, 0)         # write 1 / read slot
W0: Slot = (1, 1, 0)         # write 0
IDLE: Slot = (0, 0, 0)
RST_LOW: Slot = (1, 1, 1)
RESET = [RST_LOW] * 8 + [W1] + [IDLE] * 8   # presence sampled in slot 9
PRESENCE_SLOT = 9


def crc8(data) -> int:
    """Dallas/Maxim CRC-8 (x^8 + x^5 + x^4 + 1, LSB first), bitwise from the
    polynomial definition (test-side copy, independent of the model)."""
    crc = 0
    for b in data:
        for i in range(8):
            mix = (crc ^ (b >> i)) & 1
            crc >>= 1
            if mix:
                crc ^= 0x8C
    return crc


def write_slots(data) -> List[Slot]:
    return [W0 if not (b >> i) & 1 else W1 for b in data for i in range(8)]


def read_slots(n) -> List[Slot]:
    return [W1] * (8 * n)


def to_words(slots: List[Slot]) -> List[int]:
    slots = list(slots) + [IDLE] * (-len(slots) % 5)
    words = []
    for i in range(0, len(slots), 5):
        w = 0
        for k, (a, b, c) in enumerate(slots[i:i + 5]):
            w |= (a | (b << 1) | (c << 2)) << (3 * k)
        words.append(w)
    return words


def bytes_of(samples: List[int]) -> List[int]:
    return [sum(samples[8 * i + k] << k for k in range(8)) for i in range(len(samples) // 8)]


async def ow_run(host, slots: List[Slot], timeout_ns=None) -> List[int]:
    """Feed the slot words, collect one RX word per TX word; returns one
    sample per slot (padding removed). Keeps at most 6 words in flight so the
    RX FIFO (4 words) never fills up (the lane would stall inside a slot)."""
    words = to_words(slots)
    t_limit = now_ns() + (timeout_ns or (len(words) * 5 * SLOT_NS * 2 + 500_000))
    got: List[int] = []
    sent = 0
    while len(got) < len(words):
        assert now_ns() < t_limit, f"1-Wire timeout: sent {sent}/{len(words)}, got {len(got)}"
        fstat = await host.read1(0x02)
        busy = False
        if host.rx_not_empty(fstat, LANE):
            got += await host.rxf_read(LANE, 1)
            busy = True
        if sent < len(words) and not host.tx_full(fstat, LANE) and sent - len(got) < 6:
            await host.txf_write(LANE, [words[sent]])
            sent += 1
            busy = True
        if not busy:
            await wait_ns(20_000)
    assert all(w & 0x07FF == 0 for w in got), [hex(w) for w in got]
    samples = [(w >> (11 + k)) & 1 for w in got for k in range(5)]
    return samples[:len(slots)]


class OpenDrainMonitor:
    """DQ may only be pulled low: uio_oe = 1 with uio_out = 1 is a push-pull high."""

    def __init__(self, dut, pin):
        self.dut, self.mask, self.errors = dut, 1 << pin, []
        self._t = cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await First(self.dut.uio_oe.value_change, self.dut.uio_out.value_change)
            await ReadOnly()
            oe, out = self.dut.uio_oe.value, self.dut.uio_out.value
            if not (oe.is_resolvable and out.is_resolvable) or int(oe) & int(out) & self.mask:
                self.errors.append(f"{now_ns():.0f} ns: oe={oe} out={out}")

    def stop(self):
        self._t.cancel()


async def setup(dut, **slave_kw):
    host = await bringup(dut)
    bus = UioBus.get(dut)
    bus.release_all()
    await bus.clear_contention()
    slave = OneWireSlave(dut, PIN, **slave_kw).start()
    odm = OpenDrainMonitor(dut, PIN)
    await host.load(assemble("onewire_master"))
    return host, bus, slave, odm


async def finish(host, bus, slave, odm, tag):
    await wait_ns(20_000)
    slave.stop()
    odm.stop()
    assert not slave.errors, f"{tag}: OneWireSlave errors:\n  " + "\n  ".join(slave.errors[:20])
    assert not odm.errors, f"{tag}: open-drain violations: {odm.errors[:5]}"
    assert bus.contention_seen() == 0
    assert await host.rx_empty(LANE), f"{tag}: extra RX words"
    await host.check_flags_clean(f"{tag}: ")


@cocotb.test()
async def test_onewire_reset_presence(dut):
    """Reset + presence with the two extreme compliant devices (presence low
    15..75 us and 60..120 us after the release) and with no device."""
    for kw, present in (({"t_pdhigh_us": 15, "t_pdlow_us": 60}, True),
                        ({"t_pdhigh_us": 60, "t_pdlow_us": 60}, True),
                        ({"t_pdhigh_us": 30, "t_pdlow_us": 240}, True),
                        ({"present": False}, False)):
        host, bus, slave, odm = await setup(dut, **kw)
        s = await ow_run(host, RESET + RESET)
        for k in (0, len(RESET)):
            assert s[k + PRESENCE_SLOT] == (0 if present else 1), (kw, s)
            assert s[k + PRESENCE_SLOT - 1] == 1, (kw, s)       # 4 us after the release
        await finish(host, bus, slave, odm, f"presence {kw}")
        assert slave.resets == 2
        dut._log.info(f"reset/presence ok: {kw}")


@cocotb.test()
async def test_onewire_read_rom(dut):
    """READ ROM (0x33): 8 bytes, family code 0x28, CRC8 over bytes 0..6
    checked here; the device transmits its 0 bits for the minimum tRDV."""
    rom = make_rom(0x1234_5678_9ABC)
    host, bus, slave, odm = await setup(dut, rom=rom)
    s = await ow_run(host, RESET + write_slots([0x33]) + read_slots(8))
    assert s[PRESENCE_SLOT] == 0
    echo = bytes_of(s[len(RESET):len(RESET) + 8])
    got = bytes_of(s[len(RESET) + 8:])
    assert echo == [0x33], echo
    assert bytes(got) == rom, f"ROM {bytes(got).hex()} != {rom.hex()}"
    assert got[0] == 0x28 and crc8(got[:7]) == got[7], f"CRC {crc8(got[:7]):02x} vs {got[7]:02x}"
    await finish(host, bus, slave, odm, "read rom")
    assert slave.selected == ["read_rom"]
    dut._log.info(f"READ ROM {bytes(got).hex()} (CRC ok)")


@cocotb.test()
async def test_onewire_scratchpad(dut):
    """SKIP ROM + WRITE SCRATCHPAD (TH, TL, CONFIG), then SKIP ROM + READ
    SCRATCHPAD (9 bytes, CRC checked). The device holds its 0 bits for 59 us
    (longest legal): the master's 68 us slot must leave tREC after it."""
    rng = random.Random(0x1E)
    host, bus, slave, odm = await setup(dut, read0_low_us=59)
    data = [rng.randrange(256) for _ in range(3)]
    s = await ow_run(host, RESET + write_slots([0xCC, 0x4E] + data))
    assert s[PRESENCE_SLOT] == 0 and bytes_of(s[len(RESET):]) == [0xCC, 0x4E] + data
    s = await ow_run(host, RESET + write_slots([0xCC, 0xBE]) + read_slots(9))
    sp = bytes_of(s[len(RESET) + 16:])
    assert sp[2:5] == data, f"scratchpad {bytes(sp).hex()}, TH/TL/CFG written {bytes(data).hex()}"
    assert crc8(sp[:8]) == sp[8], f"scratchpad CRC {crc8(sp[:8]):02x} vs {sp[8]:02x}"
    await finish(host, bus, slave, odm, "scratchpad")
    assert slave.written == [bytes(data)] and slave.commands == [0x4E, 0xBE]
    dut._log.info(f"scratchpad {bytes(sp).hex()} (CRC ok)")


@cocotb.test()
async def test_onewire_match_rom(dut):
    """MATCH ROM with this device's ROM selects it (READ SCRATCHPAD answers);
    with another ROM the device stays silent (reads are all 1)."""
    rom = make_rom(0xA5A5_0000_5A5A)
    host, bus, slave, odm = await setup(dut, rom=rom)
    other = make_rom(0xA5A5_0000_5A5B)
    s = await ow_run(host, RESET + write_slots([0x55]) + write_slots(rom) + write_slots([0xBE])
                     + read_slots(2) + RESET + write_slots([0x55]) + write_slots(other)
                     + write_slots([0xBE]) + read_slots(2))
    n = len(RESET) + 80
    assert bytes_of(s[n:n + 16]) == list(slave.scratchpad()[:2])
    assert bytes_of(s[2 * n + 16:]) == [0xFF, 0xFF]
    await finish(host, bus, slave, odm, "match rom")
    assert slave.selected == ["match_rom", "match_rom_other"]
