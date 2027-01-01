"""SPI controller model, mode 0 (CPOL = 0, CPHA = 0), for testing an SPI target.

Written from the Motorola / NXP SPI definition (e.g. NXP "SPI Block Guide"
V04, clock phase and polarity; the same convention as test/models/spi.py):
  - SCK idles low (CPOL = 0). CS_N low selects the target.
  - CPHA = 0: both sides sample on the leading (rising) edges and change
    their data on the trailing (falling) edges. The first bit is put on
    the line when CS_N falls (controller: MOSI; target: MISO), before the
    first rising edge.
  - 8-bit words, MSB first; several words per CS_N frame.
The controller drives SCK, MOSI and CS_N push-pull on uio pins (UioPushPull,
the external side of test/tb.v's uio_bus_model) and samples MISO on the
resolved bus (dut.uio_bus) at every rising SCK edge.

Timing parameters (ns): half period (f_SCK = 1 / (2 * half)), t_lead (CS_N
fall to the first rising edge), t_lag (last falling edge to CS_N rise),
t_idle (CS_N high between frames), t_mosi (MOSI change after the falling
edge; 0 = same time step as the edge).
Checks (each appends to `errors`, time stamp in ns), the controller's input
requirements on MISO:
  - setup: MISO changed less than t_su before a sampling (rising) edge, or in
    the same time step (then the old value is sampled);
  - hold: MISO changed less than t_h after a sampling edge;
  - MISO X/Z at a sampling edge.
A frame may end after any number of bits (`bits` argument): this models a
controller that deasserts CS_N in the middle of a word.
"""

from __future__ import annotations

import dataclasses
from typing import List, Optional

import cocotb
from cocotb.triggers import ReadOnly, Timer

from .pins import SignalBit, UioPushPull, now_ps


@dataclasses.dataclass
class SpiFrame:
    mosi: List[int]           # bytes sent (last one partial if bits % 8)
    miso: List[int]           # bytes received (same length)
    bits: int
    t_start_ps: int
    t_end_ps: int


class SpiController:
    def __init__(self, dut, sck: int, mosi: int, cs: int, miso: int, half_ns: float = 200,
                 t_lead_ns: Optional[float] = None, t_lag_ns: Optional[float] = None,
                 t_idle_ns: Optional[float] = None, t_mosi_ns: float = 0.0,
                 t_su_ns: float = 10.0, t_h_ns: float = 5.0, name: str = "spi_ctrl"):
        self.dut = dut
        self.sck = UioPushPull(dut, sck)
        self.mosi = UioPushPull(dut, mosi)
        self.cs = UioPushPull(dut, cs)
        self.miso = SignalBit(dut.uio_bus, miso, name="MISO")
        self.half_ps = int(half_ns * 1000)
        self.lead_ps = int((half_ns if t_lead_ns is None else t_lead_ns) * 1000)
        self.lag_ps = int((half_ns if t_lag_ns is None else t_lag_ns) * 1000)
        self.idle_ps = int((2 * half_ns if t_idle_ns is None else t_idle_ns) * 1000)
        self.mosi_ps = int(t_mosi_ns * 1000)
        self.su_ps = int(t_su_ns * 1000)
        self.h_ps = int(t_h_ns * 1000)
        self.name = name
        self.errors: List[str] = []
        self.frames: List[SpiFrame] = []
        self._miso_changes: List[int] = []
        self._samples: List[int] = []
        self._t_fall: Optional[int] = None
        self._t_cs_fall: Optional[int] = None
        # MISO change delays (ps) after the last SCK falling edge / CS_N fall
        # (whichever came last); for reporting the target's output timing
        self.miso_delays_ps: List[int] = []
        self._mon = None
        self.sck.set(0)
        self.mosi.set(0)
        self.cs.set(1)

    @property
    def f_sck_hz(self) -> float:
        return 1e12 / (2 * self.half_ps)

    def start(self) -> "SpiController":
        if self._mon is None:
            self._mon = cocotb.start_soon(self._monitor())
        return self

    def stop(self) -> None:
        if self._mon is not None:
            self._mon.cancel()
            self._mon = None

    def _err(self, msg: str) -> None:
        self.errors.append(f"{now_ps() / 1000:.1f} ns: {self.name}: {msg}")

    async def _monitor(self):
        while True:
            await self.miso.wait_change()
            self._miso_changes.append(now_ps())
            t = now_ps()
            ref = max([x for x in (self._t_fall, self._t_cs_fall) if x is not None], default=None)
            if ref is not None and self._t_cs_fall is not None and t - ref < 2 * self.half_ps:
                self.miso_delays_ps.append(t - ref)
            for ts in reversed(self._samples):
                if t - ts > self.h_ps:
                    break
                if t >= ts:
                    self._err(f"MISO changed {(t - ts) / 1000:.1f} ns after the sampling edge "
                              f"< t_h {self.h_ps / 1000} ns")
                    break

    async def _sample(self) -> int:
        """Sample MISO at the rising edge that is being driven in this time step."""
        t = now_ps()
        for tc in reversed(self._miso_changes):
            if tc < t - self.su_ps:
                break
            self._err(f"MISO changed {(t - tc) / 1000:.1f} ns before the sampling edge "
                      f"< t_su {self.su_ps / 1000} ns")
            break
        self._samples.append(t)
        v = self.miso.get()
        if v not in ("0", "1"):
            self._err(f"MISO = {v} at the sampling edge")
            return 0
        return int(v)

    async def _wait(self, ps: int) -> None:
        if ps > 0:
            await Timer(ps, unit="ps")

    async def transfer(self, data: List[int], bits: Optional[int] = None) -> List[int]:
        """One CS_N frame: clock `bits` bits (default 8 * len(data)) of `data`
        (MSB first) and return the MISO bytes (a partial last byte holds the
        bits received so far, right-aligned)."""
        nbits = 8 * len(data) if bits is None else bits
        assert 0 <= nbits <= 8 * len(data)
        out_bits = [(data[i // 8] >> (7 - i % 8)) & 1 for i in range(nbits)]
        t0 = now_ps()
        self.cs.set(0)
        self._t_cs_fall = t0
        self._t_fall = None
        if out_bits:
            self.mosi.set(out_bits[0])
        await self._wait(self.lead_ps)
        in_bits = []
        for i in range(nbits):
            await ReadOnly()
            in_bits.append(await self._sample())
            await Timer(1, unit="ps")          # leave ReadOnly; the edge lands here
            self.sck.set(1)
            await self._wait(self.half_ps - 1)
            self.sck.set(0)
            self._t_fall = now_ps()
            if i + 1 < nbits:
                if self.mosi_ps:
                    await self._wait(self.mosi_ps)
                    self.mosi.set(out_bits[i + 1])
                    await self._wait(self.half_ps - self.mosi_ps)
                else:
                    self.mosi.set(out_bits[i + 1])
                    await self._wait(self.half_ps)
        await self._wait(self.lag_ps)
        self.cs.set(1)
        self._t_cs_fall = None
        t1 = now_ps()
        await self._wait(self.idle_ps)
        miso = []
        for i in range(0, nbits, 8):
            v = 0
            for b in in_bits[i:i + 8]:
                v = (v << 1) | b
            miso.append(v)
        self.frames.append(SpiFrame(list(data[:(nbits + 7) // 8]), miso, nbits, t0, t1))
        return miso
