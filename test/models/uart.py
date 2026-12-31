"""UART (asynchronous serial) source and sink models.

Frame format (standard asynchronous serial, as in TIA-232 / 16550-style UARTs):
idle line = 1; start bit = 0; `data_bits` (5..8) data bits, LSB first;
optional parity bit (even: data + parity has an even number of 1s; odd:
odd number); `stop_bits` (1 or 2) stop bits = 1. All bits are 1/baud long.

UartSource drives one pin (any driver with .set(), e.g. PortBit(dut.ui_in, 0)).
  - Edges are placed at t0 + round(k * T) ps with T = 1e12 / (baud * (1 + err))
    where err = baud_error_pct / 100, so long frames do not accumulate
    rounding drift. A non-zero baud_error_pct deliberately skews the rate.
  - send(..., parity_error=True) sends the wrong parity bit;
    send(..., framing_error=True) sends 0 for the (first) stop bit.
  - Sends are serialised with a lock; frames follow back-to-back unless
    gap_bits > 0 adds idle time after each frame.

UartSink monitors one pin (SignalBit, e.g. SignalBit(dut.uo_out, 0)).
  - Receiver model: waits for the line to be idle (1), detects the 1->0 edge
    of the start bit, then samples at the nominal mid-bit points
    t0 + (k + 0.5) * T_nominal. The start bit must still be 0 at its middle
    (otherwise the edge is counted as a glitch and ignored).
  - Errors per frame: parity mismatch, framing (a stop bit sampled 0), and
    'x'/'z' seen at a sample point.
  - Because sampling uses the nominal rate, a transmitter that is off by more
    than about +-(0.5 / frame_bits) fails with framing errors, as a real
    receiver would; check tolerance with the measured rate instead.
  - Bit period measurement: every transition inside a frame is timestamped.
    Transition j at time dt_j after the start edge is assigned bit index
    k_j = round(dt_j / T_nominal); the period is the least-squares fit
    T = sum(k*dt) / sum(k*k) (per frame, and pooled over all frames).
    baud_error_pct() = (T_nominal / T_measured - 1) * 100, i.e. positive when
    the transmitter is faster than nominal.
  - Timing resolution is 1 ps (the tb uses `timescale 1ns/1ps`). In a
    synchronous DUT, transitions are quantised to the DUT clock, so the
    measured error includes the clock-divider rounding error (which is what
    a real receiver sees).
"""

from __future__ import annotations

import dataclasses
from typing import List, Optional

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import First, Lock, Timer, with_timeout

from .pins import SignalBit, now_ps

PARITY_MODES = ("none", "even", "odd")


def _check_cfg(data_bits, parity, stop_bits, baud):
    if not 5 <= data_bits <= 8:
        raise ValueError("data_bits must be 5..8")
    if parity not in PARITY_MODES:
        raise ValueError(f"parity must be one of {PARITY_MODES}")
    if stop_bits not in (1, 2):
        raise ValueError("stop_bits must be 1 or 2")
    if baud <= 0:
        raise ValueError("baud must be > 0")


def parity_bit(data: int, data_bits: int, parity: str) -> Optional[int]:
    ones = bin(data & ((1 << data_bits) - 1)).count("1")
    if parity == "even":
        return ones & 1
    if parity == "odd":
        return (ones & 1) ^ 1
    return None


class UartSource:
    def __init__(self, pin, baud: float, data_bits: int = 8, parity: str = "none",
                 stop_bits: int = 1, baud_error_pct: float = 0.0, name: str = "uart_src"):
        _check_cfg(data_bits, parity, stop_bits, baud)
        self.pin = pin
        self.baud = baud
        self.data_bits = data_bits
        self.parity = parity
        self.stop_bits = stop_bits
        self.baud_error_pct = baud_error_pct
        self.name = name
        self._lock = Lock()
        self.pin.set(1)  # idle

    @property
    def bit_period_ps(self) -> float:
        return 1e12 / (self.baud * (1.0 + self.baud_error_pct / 100.0))

    def frame_bits(self, data: int, parity_error=False, framing_error=False) -> List[int]:
        bits = [0] + [(data >> i) & 1 for i in range(self.data_bits)]
        p = parity_bit(data, self.data_bits, self.parity)
        if p is not None:
            bits.append(p ^ (1 if parity_error else 0))
        stops = [1] * self.stop_bits
        if framing_error:
            stops[0] = 0
        return bits + stops

    async def send(self, data, *, parity_error: bool = False, framing_error: bool = False,
                   gap_bits: float = 0.0) -> None:
        """Send one int or an iterable of ints (each masked to data_bits)."""
        items = [data] if isinstance(data, int) else list(data)
        async with self._lock:
            for d in items:
                d &= (1 << self.data_bits) - 1
                bits = self.frame_bits(d, parity_error, framing_error)
                T = self.bit_period_ps
                t0 = now_ps()
                for k, b in enumerate(bits):
                    target = t0 + round(k * T)
                    if target > now_ps():
                        await Timer(target - now_ps(), unit="ps")
                    self.pin.set(b)
                last = t0 + round(len(bits) * T)
                if last > now_ps():
                    await Timer(last - now_ps(), unit="ps")
                self.pin.set(1)
                end = t0 + round((len(bits) + gap_bits) * T)
                if end > now_ps():
                    await Timer(end - now_ps(), unit="ps")


@dataclasses.dataclass
class UartFrame:
    data: Optional[int]
    t_start_ps: int
    parity_ok: Optional[bool]          # None when parity == 'none'
    framing_ok: bool
    errors: List[str]
    edges_ps: List[int]                # transition times relative to the start edge
    bit_period_ps: Optional[float]     # least-squares estimate from edges_ps

    @property
    def ok(self) -> bool:
        return not self.errors


class UartSink:
    def __init__(self, pin: SignalBit, baud: float, data_bits: int = 8, parity: str = "none",
                 stop_bits: int = 1, name: str = "uart_sink"):
        _check_cfg(data_bits, parity, stop_bits, baud)
        self.pin = pin
        self.baud = baud
        self.data_bits = data_bits
        self.parity = parity
        self.stop_bits = stop_bits
        self.name = name
        self.frames: List[UartFrame] = []
        self.glitches = 0
        self._queue: Queue = Queue()
        self._task = None

    @property
    def bit_period_ps(self) -> float:
        return 1e12 / self.baud

    def start(self) -> "UartSink":
        if self._task is None:
            self._task = cocotb.start_soon(self._run())
        return self

    def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None

    async def recv(self, timeout_ns: Optional[float] = None) -> UartFrame:
        if timeout_ns is None:
            return await self._queue.get()
        return await with_timeout(self._queue.get(), timeout_ns, "ns")

    async def recv_bytes(self, n: int, timeout_ns: Optional[float] = None) -> List[int]:
        out = []
        for _ in range(n):
            f = await self.recv(timeout_ns)
            out.append(f.data)
        return out

    def error_frames(self) -> List[UartFrame]:
        return [f for f in self.frames if f.errors]

    def measured_bit_period_ps(self) -> Optional[float]:
        """Pooled least-squares bit period over all received frames."""
        T = self.bit_period_ps
        num = den = 0.0
        for f in self.frames:
            for dt in f.edges_ps:
                k = round(dt / T)
                if k > 0:
                    num += k * dt
                    den += k * k
        return num / den if den else None

    def baud_error_pct(self) -> Optional[float]:
        Tm = self.measured_bit_period_ps()
        return None if Tm is None else (self.bit_period_ps / Tm - 1.0) * 100.0

    async def _sample_at(self, t_abs: float, t0: int, edges: List[int]) -> str:
        target = int(round(t_abs))
        last = self.pin.get()
        while now_ps() < target:
            timer = Timer(target - now_ps(), unit="ps")
            res = await First(timer, self.pin.change)
            if res is timer:
                break
            v = self.pin.get()
            if v != last:
                edges.append(now_ps() - t0)
                last = v
        return self.pin.get()

    async def _run(self) -> None:
        T = self.bit_period_ps
        while True:
            await self.pin.wait_value("1")
            await self.pin.wait_value("0")
            t0 = now_ps()
            edges: List[int] = []
            errors: List[str] = []
            v = await self._sample_at(t0 + 0.5 * T, t0, edges)
            if v != "0":
                self.glitches += 1
                continue
            data = 0
            bad_x = False
            for i in range(self.data_bits):
                v = await self._sample_at(t0 + (1.5 + i) * T, t0, edges)
                if v not in ("0", "1"):
                    bad_x = True
                    errors.append(f"data bit {i} sampled '{v}'")
                elif v == "1":
                    data |= 1 << i
            n = 1 + self.data_bits
            parity_ok = None
            exp = parity_bit(data, self.data_bits, self.parity)
            if exp is not None:
                v = await self._sample_at(t0 + (n + 0.5) * T, t0, edges)
                n += 1
                parity_ok = v == str(exp)
                if not parity_ok:
                    errors.append(f"parity error (got '{v}', expected {exp})")
            framing_ok = True
            for s in range(self.stop_bits):
                v = await self._sample_at(t0 + (n + 0.5) * T, t0, edges)
                n += 1
                if v != "1":
                    framing_ok = False
                    errors.append(f"framing error (stop bit {s} sampled '{v}')")
            num = sum(round(dt / T) * dt for dt in edges if round(dt / T) > 0)
            den = sum(round(dt / T) ** 2 for dt in edges if round(dt / T) > 0)
            frame = UartFrame(
                data=None if bad_x else data,
                t_start_ps=t0,
                parity_ok=parity_ok,
                framing_ok=framing_ok,
                errors=errors,
                edges_ps=edges,
                bit_period_ps=(num / den) if den else None,
            )
            self.frames.append(frame)
            self._queue.put_nowait(frame)
