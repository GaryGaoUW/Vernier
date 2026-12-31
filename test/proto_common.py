# SPDX-License-Identifier: Apache-2.0
"""Shared helpers for the end-to-end protocol tests (V3):
test_proto_uart.py, test_proto_spi.py, test_proto_i2c.py, test_concurrency.py.

Flow of every test: assemble programs/*.vasm with tools/vasm.py -> image dict ->
vernier.Device.load() over the host SPI port (pins only) -> run -> check the
pins with the independent bus models in test/models/.

Not a cocotb test module (no tests here).
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, List, Optional

from cocotb.triggers import ClockCycles, Lock, Timer
from cocotb.utils import get_sim_time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import vasm  # noqa: E402
from vernier import Device, validate  # noqa: E402
from vernier.sim import CLK_NS, reset, start_clock  # noqa: E402
from vernier.transport import CSN_BIT, MOSI_BIT, SCK_BIT, CocotbTransport  # noqa: E402

from models.pins import VectorWriter  # noqa: E402

PROGRAMS = ROOT / "programs"
SYSCLK = 1e9 / CLK_NS  # 50 MHz

FSTAT = 0x02
FLAGS = 0x03


def lane_reg(lane: int, off: int) -> int:
    return 0x10 + 0x10 * lane + off


# ---------------------------------------------------------------------------
# Host transport that shares ui_in with the bus models
# ---------------------------------------------------------------------------
class SharedUiTransport(CocotbTransport):
    """CocotbTransport whose ui_in writes go through the models' VectorWriter.

    CocotbTransport read-modify-writes ui_in directly. A UartSource on ui_in[0]
    uses models.pins.VectorWriter. Two writers in the same time step would lose
    one update (cocotb applies only the last write), see models/pins.py. Here
    both go through the one VectorWriter, so they cannot collide.
    """

    def _set_bits(self, **bits) -> None:
        pos = {"sck": SCK_BIT, "mosi": MOSI_BIT, "csn": CSN_BIT}
        VectorWriter.get(self.dut.ui_in).set_bits({pos[k]: (1 if v else 0) for k, v in bits.items()})


class Host:
    """Device + a lock: several protocol tasks share one host SPI port."""

    def __init__(self, dut):
        self.dut = dut
        self.t = SharedUiTransport(dut, sck_half_period_ns=100, clk_period_ns=CLK_NS)
        self.d = Device(self.t, check_header=True)
        self.lock = Lock()
        self.n_xfers = 0

    async def _locked(self, coro_fn, *a):
        async with self.lock:
            self.n_xfers += 1
            return await coro_fn(*a)

    async def load(self, image):
        return await self._locked(self.d.load, image)

    async def read1(self, addr):
        return await self._locked(self.d.read1, addr)

    async def read_reg(self, addr, n=1):
        return await self._locked(self.d.read_reg, addr, n)

    async def write_reg(self, addr, values):
        return await self._locked(self.d.write_reg, addr, values)

    async def txf_write(self, lane, words):
        return await self._locked(self.d.txf_write, lane, words)

    async def rxf_read(self, lane, n=1):
        return await self._locked(self.d.rxf_read, lane, n)

    # FSTAT fields (spec 3.1)
    @staticmethod
    def rx_not_empty(fstat, lane):
        return (fstat >> lane) & 1

    @staticmethod
    def rx_full(fstat, lane):
        return (fstat >> (4 + lane)) & 1

    @staticmethod
    def tx_empty(fstat, lane):
        return (fstat >> (8 + lane)) & 1

    @staticmethod
    def tx_full(fstat, lane):
        return (fstat >> (12 + lane)) & 1

    async def check_flags_clean(self, what=""):
        """FLAGS (spec 3.1): no TXOVF, RXUNF or HALT on any lane."""
        flags = await self.read1(FLAGS)
        assert flags & 0x0FFF == 0, (
            f"{what}FLAGS=0x{flags:04X}: TXOVF=0x{flags & 0xF:X} RXUNF=0x{(flags >> 4) & 0xF:X} "
            f"HALT=0x{(flags >> 8) & 0xF:X}")

    async def rx_empty(self, lane) -> bool:
        return not self.rx_not_empty(await self.read1(FSTAT), lane)


def now_ns() -> float:
    return get_sim_time(unit="ns")


async def wait_ns(t: float) -> None:
    """Timer with a float delay, rounded to the 1 ps simulator precision."""
    await Timer(max(1, round(t * 1000)), unit="ps")


# ---------------------------------------------------------------------------
# Assembly
# ---------------------------------------------------------------------------
def assemble(prog: str, defines: Optional[Dict] = None, source: Optional[str] = None) -> dict:
    """Assemble programs/<prog>.vasm (or ``source`` text) and return the image
    dict, after checking it with the loader's validator (spec 10.2)."""
    if source is None:
        img = vasm.assemble_file(str(PROGRAMS / f"{prog}.vasm"), SYSCLK, defines)
    else:
        img = vasm.assemble(source, f"{prog}.vasm", SYSCLK, defines)
    d = vasm.image_dict(img)
    validate(d)
    return d


def read_program(prog: str) -> str:
    return (PROGRAMS / f"{prog}.vasm").read_text()


def lane_clkdiv(image: dict, lane: int) -> float:
    regs = {r["addr"]: r["value"] for r in image["regs"]}
    i = regs[lane_reg(lane, 0)] or 65536
    return i + regs[lane_reg(lane, 1)] / 256


# ---------------------------------------------------------------------------
# Bring-up
# ---------------------------------------------------------------------------
async def bringup(dut, ui_idle: Optional[Dict[int, int]] = None) -> Host:
    """Clock + reset + host. ``ui_idle``: ui_in bits (other than the host bits)
    to drive before anything is loaded, e.g. {0: 1} for an idle UART line."""
    await start_clock(dut)
    await reset(dut)
    # From here on every ui_in write goes through the VectorWriter.
    w = VectorWriter.get(dut.ui_in)
    bits = {SCK_BIT: 0, MOSI_BIT: 0, CSN_BIT: 1}
    for b in range(5):
        bits[b] = 0
    bits.update(ui_idle or {})
    w.set_bits(bits)
    await ClockCycles(dut.clk, 4)
    return Host(dut)


class Stopwatch:
    def __init__(self):
        self.t0 = now_ns()

    def us(self) -> float:
        return (now_ns() - self.t0) / 1000


class EdgeRecorder:
    """Timestamps (ns) of every 0<->1 change of one bit (SignalBit)."""

    def __init__(self, bit):
        import cocotb
        self.bit = bit
        self.rise: List[float] = []
        self.fall: List[float] = []
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        prev = self.bit.get()
        while True:
            v = await self.bit.wait_change()
            if prev == "0" and v == "1":
                self.rise.append(now_ns())
            elif prev == "1" and v == "0":
                self.fall.append(now_ns())
            prev = v

    def stop(self):
        self._task.cancel()

