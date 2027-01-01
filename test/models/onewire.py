"""1-Wire slave model (DS18B20-like ROM + scratchpad responder) on one uio pin.

Written from the Maxim Integrated DS18B20 datasheet (19-7487), sections
"1-Wire Signaling", "Initialization Procedure", "Read/Write Time Slots",
"ROM Commands", "DS18B20 Function Commands", "CRC Generation", and the AC
electrical characteristics table (standard speed). Nothing here is taken
from the Vernier program under test.

Bus: open drain with a pull-up (test/tb.v uio_bus_model). The model reads the
resolved pin (dut.uio_bus) and only pulls low (dut.ext_pull_low, UioOpenDrain).

Timing limits (OneWireTiming, us, datasheet AC table):
  tSLOT  60..120   time slot        tREC   >= 1    recovery between slots
  tLOW0  60..120   write-0 low      tLOW1  1..15   write-1 / read-slot low
  tRDV   15        read data valid after the falling edge
  tRSTL  >= 480    reset low        tRSTH  >= 480  master Rx time after reset
  tPDHIGH 15..60   presence wait    tPDLOW 60..240 presence pulse
Checks (each appends to `errors`, time stamp in us):
  - every master low pulse is classified by its length: < tLOW1_min glitch,
    tLOW1 -> 1 (write 1 or read slot), tLOW1_max..tLOW0_min ambiguous
    (the device samples 15..60 us after the fall), tLOW0 -> 0,
    tLOW0_max..tRSTL_min error, >= tRSTL reset (> tRSTL_max if set: error);
  - high time before each falling edge >= tREC; falling edge to falling edge
    >= tSLOT_min + tREC_min inside a transaction; first slot >= tRSTH after
    the reset rising edge;
  - read slot (device transmits): a 0 is sent by pulling DQ low from
    `response_ns` after the fall until `read0_low_us` after it (default
    tRDV = 15 us, the latest point a master may sample); the line must go
    high when the device releases it (else the master is still pulling);
    a write-0-length low while the device transmits a 1 is an error;
  - presence: DQ must be high when the device starts the presence pulse
    (tPDHIGH after the reset rising edge) and go high when it releases it.
  tSLOT_max is only enforced through the low time (the master may idle
  between slots, which the datasheet allows).

Protocol (LSB first): reset/presence, then a ROM command:
  0x33 READ ROM (8 bytes), 0x55 MATCH ROM (64 bits in), 0xCC SKIP ROM,
  0xF0 SEARCH ROM (bit, complement, direction per ROM bit);
then a function command: 0x4E WRITE SCRATCHPAD (TH, TL, CONFIG),
  0xBE READ SCRATCHPAD (9 bytes incl. CRC, then 1s), 0x44 CONVERT T
  (completes at once: read slots return 1; temperature from `temp_raw`).
Unknown commands are logged in `unknown_cmds` and the device waits for reset.
"""

from __future__ import annotations

import dataclasses
from typing import Generator, List, Optional

import cocotb
from cocotb.triggers import ReadOnly, Timer

from .pins import SignalBit, UioOpenDrain, now_ps

US = 1_000_000  # ps


def crc8_maxim(data) -> int:
    """Dallas/Maxim CRC-8, polynomial x^8 + x^5 + x^4 + 1, LSB first, init 0
    (DS18B20 datasheet, "CRC Generation")."""
    crc = 0
    for byte in data:
        for i in range(8):
            bit = ((byte >> i) & 1) ^ (crc & 1)
            crc >>= 1
            if bit:
                crc ^= 0x8C
    return crc


def make_rom(serial: int, family: int = 0x28) -> bytes:
    """64-bit ROM: family code, 48-bit serial number (LSB first), CRC."""
    b = bytes([family]) + serial.to_bytes(6, "little")
    return b + bytes([crc8_maxim(b)])


@dataclasses.dataclass(frozen=True)
class OneWireTiming:
    """Standard speed, in us (DS18B20 datasheet, AC electrical characteristics)."""
    t_slot_min: float = 60
    t_slot_max: float = 120
    t_rec_min: float = 1
    t_low0_min: float = 60
    t_low0_max: float = 120
    t_low1_min: float = 1
    t_low1_max: float = 15
    t_rdv: float = 15
    t_rsth_min: float = 480
    t_rstl_min: float = 480
    t_rstl_max: Optional[float] = None   # 960 us matters only in parasite power
    t_pdhigh_min: float = 15
    t_pdhigh_max: float = 60
    t_pdlow_min: float = 60
    t_pdlow_max: float = 240


class OneWireSlave:
    def __init__(self, dut, pin: int, rom: Optional[bytes] = None, present: bool = True,
                 t_pdhigh_us: float = 30, t_pdlow_us: float = 120,
                 read0_low_us: Optional[float] = None, response_ns: float = 500,
                 timing: Optional[OneWireTiming] = None, name: str = "ow_slave"):
        self.t = timing or OneWireTiming()
        t = self.t
        if not t.t_pdhigh_min <= t_pdhigh_us <= t.t_pdhigh_max:
            raise ValueError("t_pdhigh_us outside tPDHIGH")
        if not t.t_pdlow_min <= t_pdlow_us <= t.t_pdlow_max:
            raise ValueError("t_pdlow_us outside tPDLOW")
        self.read0_low_us = t.t_rdv if read0_low_us is None else read0_low_us
        if not t.t_rdv <= self.read0_low_us <= t.t_slot_min:
            raise ValueError("read0_low_us must be in tRDV..tSLOT_min")
        self.dut = dut
        self.dq = SignalBit(dut.uio_bus, pin, name="DQ")
        self.drv = UioOpenDrain(dut, pin)
        self.rom = rom if rom is not None else make_rom(0x0000C0FFEE42)
        assert len(self.rom) == 8
        self.present = present
        self.t_pdh = int(t_pdhigh_us * US)
        self.t_pdl = int(t_pdlow_us * US)
        self.response_ps = int(response_ns * 1000)
        self.name = name
        # DS18B20 power-up scratchpad: +85 C, TH, TL, config 12 bit, FFh, rsvd, 10h
        self.scratch = bytearray([0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10])
        self.temp_raw = 0x0191          # +25.0625 C, loaded by CONVERT T
        self.errors: List[str] = []
        self.resets = 0
        self.slots = 0
        self.selected: List[str] = []   # ROM command per transaction
        self.commands: List[int] = []   # function commands
        self.unknown_cmds: List[int] = []
        self.written: List[bytes] = []  # WRITE SCRATCHPAD payloads
        self._task = None
        self._gen: Optional[Generator] = None
        self._req = None
        self._t_rise: Optional[int] = None
        self._t_fall_prev: Optional[int] = None
        self._t_reset_rise: Optional[int] = None

    # -- public --------------------------------------------------------------
    def start(self) -> "OneWireSlave":
        if self._task is None:
            self.drv.release()
            self._task = cocotb.start_soon(self._run())
        return self

    def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None
        self.drv.release()

    def scratchpad(self) -> bytes:
        s = bytes(self.scratch)
        return s + bytes([crc8_maxim(s)])

    # -- helpers ---------------------------------------------------------------
    def _err(self, msg: str) -> None:
        self.errors.append(f"{now_ps() / US:.3f} us: {msg}")

    async def _settle(self) -> None:
        await Timer(1, unit="ps")
        await ReadOnly()

    async def _wait_level(self, v: str) -> None:
        """Until DQ settles at v (returns at once if it already is)."""
        while self.dq.get() != v:
            await self.dq.wait_change()
            await ReadOnly()

    # -- bus layer ---------------------------------------------------------------
    async def _run(self):
        t = self.t
        await self._wait_level("1")
        self._t_rise = None          # unknown how long DQ was high before start()
        while True:
            await self._wait_level("0")
            t0 = now_ps()
            if self._t_rise is not None and t0 - self._t_rise < t.t_rec_min * US:
                self._err(f"recovery {(t0 - self._t_rise) / US:.3f} us < tREC {t.t_rec_min} us")
            if self._t_reset_rise is not None:
                if t0 - self._t_reset_rise < t.t_rsth_min * US:
                    self._err(f"slot {(t0 - self._t_reset_rise) / US:.1f} us after reset "
                              f"< tRSTH {t.t_rsth_min} us")
                self._t_reset_rise = None
            elif self._t_fall_prev is not None and self._req is not None:
                gap = t0 - self._t_fall_prev
                if gap < (t.t_slot_min + t.t_rec_min) * US:
                    self._err(f"slot start {gap / US:.3f} us after the previous one "
                              f"< tSLOT + tREC {t.t_slot_min + t.t_rec_min} us")
            self._t_fall_prev = t0
            req = self._req
            if req is not None and req[0] == "tx" and req[1] == 0:
                t1 = await self._send_zero(t0)
                if t1 is None:
                    continue
            else:
                await self._wait_level("1")
                t1 = now_ps()
            self._t_rise = t1
            low = (t1 - t0) / US
            if low >= t.t_rstl_min:
                if t.t_rstl_max is not None and low > t.t_rstl_max:
                    self._err(f"reset low {low:.1f} us > tRSTL max {t.t_rstl_max} us")
                await self._reset(t1)
                continue
            bit = self._classify(low, req)
            self.slots += 1
            if req is not None:
                self._advance(bit if req[0] == "rx" else None)

    def _classify(self, low: float, req) -> Optional[int]:
        t = self.t
        if low < t.t_low1_min:
            self._err(f"low pulse {low:.3f} us < tLOW1 min {t.t_low1_min} us")
            return None
        if low <= t.t_low1_max:
            return 1
        if low < t.t_low0_min:
            self._err(f"low pulse {low:.3f} us between tLOW1 max {t.t_low1_max} and "
                      f"tLOW0 min {t.t_low0_min} us (bit undefined)")
            return None
        if low <= t.t_low0_max:
            if req is not None and req[0] == "tx":
                self._err(f"write-0 low ({low:.3f} us) in a read slot (device sends 1)")
            return 0
        self._err(f"low pulse {low:.3f} us > tLOW0 max {t.t_low0_max} us and < tRSTL "
                  f"{t.t_rstl_min} us")
        return None

    async def _send_zero(self, t0: int) -> Optional[int]:
        """Read slot, device sends 0: hold DQ low until t0 + read0_low.
        Returns None when the slot is done, else the time DQ finally rose
        (the master kept pulling: the caller classifies the low time)."""
        await Timer(self.response_ps, unit="ps")
        await ReadOnly()
        if self.dq.get() != "0":
            self._err(f"master low < response time {self.response_ps / 1000:.0f} ns in a read slot")
        await Timer(1, unit="ps")
        self.drv.set(0)
        end = t0 + int(self.read0_low_us * US)
        await Timer(max(1, end - now_ps()), unit="ps")
        self.drv.release()
        await self._settle()
        if self.dq.get() == "1":
            self._t_rise = now_ps()
            self.slots += 1
            self._advance(None)
            return None
        # the master still pulls: a reset (checked by the caller) or an error
        await self._wait_level("1")
        t1 = now_ps()
        if t1 - t0 < self.t.t_rstl_min * US:
            self._err(f"DQ still low when the device releases its 0 bit "
                      f"({self.read0_low_us} us after the fall): master low "
                      f"{(t1 - t0) / US:.3f} us in a read slot")
        return t1

    async def _reset(self, t_rise: int) -> None:
        self.resets += 1
        self._gen = None
        self._req = None
        self._t_fall_prev = None
        self._t_reset_rise = t_rise
        if not self.present:
            return
        await Timer(self.t_pdh, unit="ps")
        await ReadOnly()
        if self.dq.get() != "1":
            self._err("DQ low when the presence pulse starts (master pulls during tPDHIGH)")
            await self._wait_level("1")
        await Timer(1, unit="ps")
        self.drv.set(0)
        await Timer(self.t_pdl, unit="ps")
        self.drv.release()
        await self._settle()
        if self.dq.get() != "1":
            self._err("DQ still low after the presence pulse (master pulls)")
            await self._wait_level("1")
        self._t_rise = now_ps()
        self._gen = self._protocol()
        self._req = next(self._gen)

    def _advance(self, bit: Optional[int]) -> None:
        if self._gen is None:
            return
        try:
            self._req = self._gen.send(bit)
        except StopIteration:
            self._gen = None
            self._req = None

    # -- protocol layer --------------------------------------------------------
    # The generator yields ("rx",) to receive a bit (gets the bit or None
    # for an undefined slot) and ("tx", b) to send one.
    def _rx_byte(self):
        v = 0
        for i in range(8):
            b = yield ("rx",)
            if b is None:
                return None
            v |= b << i
        return v

    def _tx_bytes(self, data):
        for byte in data:
            for i in range(8):
                yield ("tx", (byte >> i) & 1)

    def _protocol(self):
        cmd = yield from self._rx_byte()
        if cmd is None:
            return
        if cmd == 0x33:
            self.selected.append("read_rom")
            yield from self._tx_bytes(self.rom)
            return
        if cmd == 0xCC:
            self.selected.append("skip_rom")
        elif cmd == 0x55:
            got = bytearray()
            for _ in range(8):
                b = yield from self._rx_byte()
                if b is None:
                    return
                got.append(b)
            if bytes(got) != self.rom:
                self.selected.append("match_rom_other")
                return
            self.selected.append("match_rom")
        elif cmd == 0xF0:
            for i in range(64):
                b = (self.rom[i // 8] >> (i % 8)) & 1
                yield ("tx", b)
                yield ("tx", 1 - b)
                d = yield ("rx",)
                if d != b:
                    self.selected.append("search_rom_lost")
                    return
            self.selected.append("search_rom")
        else:
            self.unknown_cmds.append(cmd)
            return
        fn = yield from self._rx_byte()
        if fn is None:
            return
        self.commands.append(fn)
        if fn == 0x4E:
            data = bytearray()
            for _ in range(3):
                b = yield from self._rx_byte()
                if b is None:
                    break
                data.append(b)
            self.scratch[2:2 + len(data)] = data
            self.written.append(bytes(data))
        elif fn == 0xBE:
            yield from self._tx_bytes(self.scratchpad())
            while True:
                yield ("tx", 1)
        elif fn == 0x44:
            self.scratch[0] = self.temp_raw & 0xFF
            self.scratch[1] = self.temp_raw >> 8
            while True:
                yield ("tx", 1)   # conversion done
        else:
            self.unknown_cmds.append(fn)
