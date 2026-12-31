"""Pin access helpers shared by the bus models.

The Tiny Tapeout pins are 8-bit vectors (ui_in, uo_out, uio_*), but a bus
model works on single pins. These helpers give bit-level access:

  SignalBit(handle, idx)   read one bit of any signal and wait for it to change.
  PortBit(handle, idx)     drive one bit of a testbench reg vector (e.g. ui_in).
  UioPushPull(dut, pin)    drive a uio pin push-pull from the outside.
  UioOpenDrain(dut, pin)   pull a uio pin low / release it (pull-up wins).
  UioBus.get(dut)          the uio board model in test/tb.v (resolved pin
                           values, contention flags).

Why the shared writers: cocotb 2.x defers writes to the ReadWrite phase and
only the last write to a handle in a time step is applied. Two models that
each read-modify-write `ui_in` in the same step would lose one update. All
writes to a vector therefore go through one VectorWriter per signal that keeps
the bits it owns in Python and writes the whole vector.

Rule for tests: once a model drives bits of a vector, write the other bits
through the same writer (`VectorWriter.get(handle).set_bit(...)`) or at least
not in the same time step as a model write.

Bit values are strings '0', '1', 'x', 'z' (lower case).
"""

from __future__ import annotations

from typing import Optional, Union

import cocotb
from cocotb.triggers import First, Timer
from cocotb.types import LogicArray
from cocotb.utils import get_sim_time

BitVal = Union[int, str, None]


def now_ps() -> int:
    return int(get_sim_time(unit="ps"))


def _norm(v) -> str:
    s = str(v).lower()
    return s if s in ("0", "1", "z") else "x"


def read_bit(handle, idx: Optional[int]) -> str:
    """Current value of bit `idx` of `handle` ('0','1','x','z')."""
    val = handle.value
    if idx is None:
        return _norm(val)
    s = str(val).lower()
    # LogicArray str() is left-to-right in declaration order; tb vectors are [N-1:0].
    return _norm(s[len(s) - 1 - idx])


class SignalBit:
    """Read-only view of one bit of a signal (or a whole 1-bit signal)."""

    def __init__(self, handle, index: Optional[int] = None, name: str = ""):
        self.handle = handle
        self.index = index
        self.name = name or (f"{handle._name}[{index}]" if index is not None else handle._name)

    def get(self) -> str:
        return read_bit(self.handle, self.index)

    def get_int(self) -> Optional[int]:
        v = self.get()
        return int(v) if v in ("0", "1") else None

    @property
    def change(self):
        """Trigger for any change of the underlying handle (may be another bit)."""
        return self.handle.value_change

    async def wait_change(self) -> str:
        old = self.get()
        while True:
            await self.handle.value_change
            new = self.get()
            if new != old:
                return new

    async def wait_value(self, v: str) -> None:
        while self.get() != v:
            await self.wait_change()


async def wait_any_change(bits) -> None:
    """Wait until any of the handles behind `bits` changes."""
    handles = {}
    for b in bits:
        handles[id(b.handle)] = b.handle
    trigs = [h.value_change for h in handles.values()]
    if len(trigs) == 1:
        await trigs[0]
    else:
        await First(*trigs)


class VectorWriter:
    """Single writer for a testbench reg vector, shared by all models."""

    _instances: dict = {}

    @classmethod
    def get(cls, handle) -> "VectorWriter":
        key = handle._path
        w = cls._instances.get(key)
        if w is None or w.handle is not handle:
            w = cls(handle)
            cls._instances[key] = w
        return w

    def __init__(self, handle):
        self.handle = handle
        self.width = len(handle)
        self._owned: dict[int, str] = {}

    def set_bit(self, idx: int, v: BitVal) -> None:
        self._owned[idx] = _to_bit(v)
        self._flush()

    def set_bits(self, mapping: dict) -> None:
        for idx, v in mapping.items():
            self._owned[idx] = _to_bit(v)
        self._flush()

    def _flush(self) -> None:
        cur = str(self.handle.value).lower()
        if len(cur) != self.width:
            cur = "x" * self.width
        bits = list(cur)  # MSB first
        for idx, v in self._owned.items():
            bits[self.width - 1 - idx] = v
        self.handle.value = LogicArray("".join(bits))


def _to_bit(v: BitVal) -> str:
    if v is None:
        return "z"
    if isinstance(v, str):
        v = v.lower()
        if v not in ("0", "1", "z", "x"):
            raise ValueError(f"bad bit value {v!r}")
        return v
    return "1" if v else "0"


class PortBit:
    """Drive one bit of a testbench reg vector (push-pull).

    set(0/1) drives the value; release() writes `release_value`
    (default 'z': a floating input, which the DUT sees as X in 4-state sims).
    """

    def __init__(self, handle, index: int, release_value: BitVal = "z", name: str = ""):
        self.writer = VectorWriter.get(handle)
        self.index = index
        self.release_value = release_value
        self.name = name or f"{handle._name}[{index}]"

    def set(self, v: BitVal) -> None:
        self.writer.set_bit(self.index, self.release_value if v is None else v)

    def release(self) -> None:
        self.set(None)


class UioBus:
    """Python side of uio_bus_model in test/tb.v (one per toplevel).

    Expects these toplevel signals: uio_bus, uio_in, uio_in_oe, ext_pull_low,
    uio_contention, uio_contention_seen, uio_contention_clear.
    Taking ownership (first get()) releases all external drivers.
    """

    _instances: dict = {}

    @classmethod
    def get(cls, dut) -> "UioBus":
        key = dut._path
        b = cls._instances.get(key)
        if b is None or b.dut is not dut:
            b = cls(dut)
            cls._instances[key] = b
        return b

    def __init__(self, dut):
        self.dut = dut
        self._pull = 0
        self._drv = ["z"] * 8  # index = pin
        self._write()

    def _write(self) -> None:
        self.dut.ext_pull_low.value = self._pull
        self.dut.uio_in.value = LogicArray("".join(reversed(self._drv)))
        self.dut.uio_in_oe.value = sum(1 << i for i, v in enumerate(self._drv) if v in ("0", "1"))

    def pull_low(self, pin: int, enable: bool) -> None:
        if enable:
            self._pull |= 1 << pin
        else:
            self._pull &= ~(1 << pin)
        self._write()

    def drive(self, pin: int, v: BitVal) -> None:
        """Push-pull drive from outside; None releases the pin."""
        self._drv[pin] = _to_bit(v)
        self._write()

    def release_all(self) -> None:
        self._pull = 0
        self._drv = ["z"] * 8
        self._write()

    def bit(self, pin: int) -> SignalBit:
        return SignalBit(self.dut.uio_bus, pin, name=f"uio[{pin}]")

    def read(self, pin: int) -> str:
        return read_bit(self.dut.uio_bus, pin)

    def contention_now(self) -> str:
        return str(self.dut.uio_contention.value)

    def contention_seen(self) -> int:
        """Sticky mask of pins that had contention since the last clear (x -> 0)."""
        s = str(self.dut.uio_contention_seen.value).lower()
        return int(s.replace("x", "0").replace("z", "0"), 2)

    async def clear_contention(self) -> None:
        self.dut.uio_contention_clear.value = 1
        await Timer(1, unit="ps")
        self.dut.uio_contention_clear.value = 0
        await Timer(1, unit="ps")


class UioPushPull:
    def __init__(self, dut, pin: int):
        self.bus = UioBus.get(dut)
        self.pin = pin
        self.name = f"uio[{pin}]"

    def set(self, v: BitVal) -> None:
        self.bus.drive(self.pin, v)

    def release(self) -> None:
        self.bus.drive(self.pin, None)


class UioOpenDrain:
    """Open-drain driver: set(0) pulls low, set(1)/release() lets the pull-up win."""

    def __init__(self, dut, pin: int):
        self.bus = UioBus.get(dut)
        self.pin = pin
        self.name = f"uio[{pin}]"

    def set(self, v: BitVal) -> None:
        self.bus.pull_low(self.pin, _to_bit(v) == "0")

    def release(self) -> None:
        self.bus.pull_low(self.pin, False)


async def call_after(delay_ps: int, fn, *args) -> None:
    if delay_ps > 0:
        await Timer(delay_ps, unit="ps")
    fn(*args)


def schedule(delay_ps: int, fn, *args):
    """Run fn(*args) after delay_ps (>= 1 ps) in a background task."""
    return cocotb.start_soon(call_after(max(1, int(delay_ps)), fn, *args))
