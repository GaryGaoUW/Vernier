"""cocotb helpers shared by the host-port tests (simulation only).

Imports cocotb lazily so the rest of the package works without it.
"""

from __future__ import annotations

from typing import List, Optional

from .device import Device
from .transport import CSN_BIT, MISO_BIT, SCK_BIT, CocotbTransport

CLK_NS = 20  # 50 MHz


def _bit(handle, i: int) -> str:
    return str(handle.value[i])


_CLOCKS: dict = {}


async def start_clock(dut, clk_ns: float = CLK_NS):
    """Start clk, or keep the clock already running on it.

    Tests call bringup/setup several times; a second Clock on the same signal
    would add edges (two drivers toggling out of phase). A running clock with
    the same period is reused; one with another period is stopped first. Clocks
    from earlier tests are finished (cocotb ends their task) and get replaced.
    """
    from cocotb.clock import Clock

    key = id(dut)
    prev = _CLOCKS.get(key)
    if prev is not None and not prev[1].done():
        if prev[2] == clk_ns:
            return prev[1]
        prev[0].stop()
    clock = Clock(dut.clk, clk_ns, unit="ns")
    task = clock.start()
    _CLOCKS[key] = (clock, task, clk_ns)
    return task


async def reset(dut, cycles: int = 10, settle: int = 8) -> None:
    """Assert rst_n for ``cycles`` clocks, release, wait ``settle`` clocks.
    Host pins are driven idle (CS_N high, SCK/MOSI low); other ui_in bits are
    left as they are (X bits become 0)."""
    from cocotb.triggers import ClockCycles
    from cocotb.types import LogicArray

    dut.ena.value = 1
    # A test may leave the testbench's external uio drivers in any state (bus
    # models change uio_in_oe / ext_pull_low). Restore the tb.v defaults so
    # every test starts from the same pins, whatever ran before it.
    if hasattr(dut, "ext_pull_low"):
        dut.ext_pull_low.value = 0
    if hasattr(dut, "uio_in_oe"):
        # tb.v default: 0xFF in 4-state simulators (uio_in = Z means released),
        # 0x00 in 2-state Verilator (it cannot hold Z).
        import cocotb
        two_state = "verilator" in (cocotb.SIM_NAME or "").lower()
        dut.uio_in_oe.value = 0 if two_state else 0xFF
    cur = dut.ui_in.value
    v = LogicArray(0, 8) if not cur.is_resolvable else LogicArray(cur)
    v[SCK_BIT] = 0
    v[6] = 0
    v[CSN_BIT] = 1
    dut.ui_in.value = v
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, cycles)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, settle)


class MisoChecker:
    """Background protocol checks on MISO (uo_out[7]), spec section 2:

    * MISO is 0/1 (never X/Z) while out of reset;
    * MISO is 0 while CS_N is high (after ``grace`` clocks for the CS_N
      synchroniser; SPEC-AMBIGUITY: spec gives no latency, we allow 4 clk);
    * MISO changes only while SCK is low or CS_N is high ("MISO changes after
      SCK falling edges").

    Errors are collected; call :meth:`check` at the end of the test.
    """

    def __init__(self, dut, grace: int = 4):
        import cocotb

        self.dut = dut
        self.grace = grace
        self.errors: List[str] = []
        self._tasks = [cocotb.start_soon(self._clk_watch()), cocotb.start_soon(self._edge_watch())]

    def _err(self, msg: str) -> None:
        from cocotb.simtime import get_sim_time

        if len(self.errors) < 20:
            self.errors.append(f"@{get_sim_time('ns'):.0f} ns: {msg}")

    async def _clk_watch(self) -> None:
        from cocotb.triggers import FallingEdge

        high_for = 0
        while True:
            await FallingEdge(self.dut.clk)
            if str(self.dut.rst_n.value) != "1":
                high_for = 0
                continue
            miso = _bit(self.dut.uo_out, MISO_BIT)
            csn = _bit(self.dut.ui_in, CSN_BIT)
            if miso not in ("0", "1"):
                self._err(f"MISO is {miso}")
            high_for = high_for + 1 if csn == "1" else 0
            if high_for > self.grace and miso != "0":
                self._err(f"MISO={miso} while CS_N high for {high_for} clk")

    async def _edge_watch(self) -> None:
        from cocotb.triggers import Edge

        prev = _bit(self.dut.uo_out, MISO_BIT)
        while True:
            await Edge(self.dut.uo_out)
            now = _bit(self.dut.uo_out, MISO_BIT)
            if now != prev:
                if (str(self.dut.rst_n.value) == "1" and _bit(self.dut.ui_in, CSN_BIT) == "0"
                        and _bit(self.dut.ui_in, SCK_BIT) == "1"):
                    self._err(f"MISO changed {prev}->{now} while SCK high")
                prev = now

    def stop(self) -> None:
        for t in self._tasks:
            t.cancel()

    def check(self) -> None:
        self.stop()
        assert not self.errors, "MISO protocol violations:\n  " + "\n  ".join(self.errors)


async def setup(dut, sck_half_period_ns: float = 100, check_miso: bool = True, **kw):
    """Start the clock, reset, and return (Device, CocotbTransport, MisoChecker|None)."""
    await start_clock(dut)
    await reset(dut)
    t = CocotbTransport(dut, sck_half_period_ns=sck_half_period_ns, clk_period_ns=CLK_NS, **kw)
    d = Device(t, check_header=True)
    chk: Optional[MisoChecker] = MisoChecker(dut) if check_miso else None
    return d, t, chk
