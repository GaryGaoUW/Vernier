"""WS2812B LED chain model (receiver side of the one-wire NRZ protocol).

Written from the Worldsemi datasheets, not from the Vernier program:
  WS2812B ("Intelligent control LED integrated light source", the original
  WS2812B datasheet), table "Data transfer time (TH+TL=1.25us+-600ns)":
    T0H 0.4 us, T1H 0.8 us, T0L 0.85 us, T1L 0.45 us, each +-150 ns;
    RES (reset / latch) low > 50 us.
  WS2812B-V5 datasheet, data transfer time table:
    T0H 220..380 ns, T1H 580..1000 ns, T0L 580..1000 ns, T1L 580..1000 ns;
    RES >= 280 us.
Protocol (both): every bit starts with a rising edge; the high time codes
the bit (T0H / T1H), the low time follows (T0L / T1L). 24 bits per LED,
G7..G0 R7..R0 B7..B0 (MSB first). The first LED keeps the first 24 bits and
forwards the rest; a low time >= RES latches the received colours in all
LEDs.

Checks (each appends to `errors`, time stamp in ns):
  - high time inside the T0H or T1H window (else the bit is undefined);
  - low time inside T0L / T1L of the bit just sent, unless it is >= RES
    (then the frame is latched); a low time between TxL max and RES is an
    error (the data stream is broken but not latched);
  - bit period TH + TL inside `period` (WS2812B: 1.25 us +- 600 ns);
  - an LED that received 1..23 bits at latch time (incomplete data);
  - X/Z on the data line.
A latched frame is appended to `frames` as a list of (G, R, B), one per LED
that received 24 bits (LEDs beyond the data keep their colour, as in the
chain). `leds` holds the current colours of the `n_leds` LEDs.
"""

from __future__ import annotations

import dataclasses
from typing import List, Optional, Tuple

import cocotb
from cocotb.triggers import ReadOnly, SimTimeoutError, with_timeout

from .pins import SignalBit, now_ps


@dataclasses.dataclass(frozen=True)
class Ws2812Timing:
    """Windows in ns (min, max)."""
    name: str
    t0h: Tuple[float, float]
    t1h: Tuple[float, float]
    t0l: Tuple[float, float]
    t1l: Tuple[float, float]
    period: Optional[Tuple[float, float]]
    res_min: float

    @classmethod
    def ws2812b(cls) -> "Ws2812Timing":
        return cls("WS2812B", (250, 550), (650, 950), (700, 1000), (300, 600), (650, 1850), 50_000)

    @classmethod
    def ws2812b_v5(cls) -> "Ws2812Timing":
        return cls("WS2812B-V5", (220, 380), (580, 1000), (580, 1000), (580, 1000), None, 280_000)


class Ws2812Chain:
    def __init__(self, din: SignalBit, n_leds: int = 8, timing: Optional[Ws2812Timing] = None,
                 name: str = "ws2812"):
        self.din = din
        self.n_leds = n_leds
        self.timing = timing or Ws2812Timing.ws2812b()
        self.name = name
        self.errors: List[str] = []
        self.frames: List[List[Tuple[int, int, int]]] = []
        self.latch_times_ns: List[float] = []
        self.leds: List[Optional[Tuple[int, int, int]]] = [None] * n_leds
        self.highs_ns: List[float] = []     # every high time seen
        self.lows_ns: List[float] = []      # every low time < RES
        self._bits: List[int] = []
        self._task = None

    def start(self) -> "Ws2812Chain":
        if self._task is None:
            self._task = cocotb.start_soon(self._run())
        return self

    def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None

    def _err(self, msg: str) -> None:
        self.errors.append(f"{now_ps() / 1000:.1f} ns: {msg}")

    @staticmethod
    def _inside(v: float, w: Tuple[float, float]) -> bool:
        return w[0] <= v <= w[1]

    async def _edge(self, timeout_ps: Optional[int] = None) -> Optional[str]:
        """Next change of DIN (settled value), or None after timeout_ps."""
        if timeout_ps is None:
            v = await self.din.wait_change()
        else:
            try:
                v = await with_timeout(self.din.wait_change(), timeout_ps, "ps")
            except SimTimeoutError:
                return None
        await ReadOnly()
        v = self.din.get()
        if v not in ("0", "1"):
            self._err(f"DIN = {v}")
        return v

    def _latch(self) -> None:
        bits = self._bits
        self._bits = []
        if not bits:
            return
        n_full = len(bits) // 24
        if len(bits) % 24 and n_full < self.n_leds:
            self._err(f"latch with {len(bits)} bits: LED {n_full} got {len(bits) % 24} of 24 bits")
        frame = []
        for i in range(min(n_full, self.n_leds)):
            v = 0
            for b in bits[24 * i:24 * i + 24]:
                v = (v << 1) | b
            px = ((v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF)
            self.leds[i] = px
            frame.append(px)
        self.frames.append(frame)
        self.latch_times_ns.append(now_ps() / 1000)

    async def _run(self):
        t = self.timing
        res_ps = int(t.res_min * 1000)
        # idle: wait for the line to be low
        while self.din.get() != "0":
            await self._edge()
        t_fall = now_ps()
        prev_bit: Optional[int] = None
        t_rise_prev: Optional[int] = None
        while True:
            # low phase: rising edge, or RES -> latch
            remaining = res_ps - (now_ps() - t_fall)
            v = await self._edge(max(1, remaining)) if remaining > 0 else None
            if v is None:
                self._latch()
                prev_bit = None
                while self.din.get() != "1":
                    await self._edge()
                v = "1"
            if v != "1":
                continue
            t_rise = now_ps()
            low = (t_rise - t_fall) / 1000
            if prev_bit is not None:
                self.lows_ns.append(low)
                win = t.t1l if prev_bit else t.t0l
                if low >= t.res_min:
                    self._latch()
                elif not self._inside(low, win):
                    self._err(f"T{prev_bit}L = {low:.1f} ns outside {win} (RES {t.res_min:.0f} ns)")
                if t.period and t_rise_prev is not None:
                    per = (t_rise - t_rise_prev) / 1000
                    if not self._inside(per, t.period) and low < t.res_min:
                        self._err(f"bit period {per:.1f} ns outside {t.period}")
            # high phase
            v = await self._edge()
            while v not in ("0",):
                v = await self._edge()
            t_fall = now_ps()
            high = (t_fall - t_rise) / 1000
            self.highs_ns.append(high)
            if self._inside(high, t.t0h):
                prev_bit = 0
            elif self._inside(high, t.t1h):
                prev_bit = 1
            else:
                self._err(f"high time {high:.1f} ns outside T0H {t.t0h} and T1H {t.t1h}")
                prev_bit = None
            if prev_bit is not None:
                self._bits.append(prev_bit)
            t_rise_prev = t_rise
