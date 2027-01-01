# SPDX-License-Identifier: Apache-2.0
"""The demo-board bridge's SPI engine against the RTL.

tools/vernier/board/vernier_host.py is the MicroPython file that runs on the
Tiny Tapeout demo board (RP2350). Its SpiBitBang class has no board
dependency; here the same class drives the DUT pins (ui_in write / uo_out
read callbacks) and the normal Device layer runs on top of it: register
access, a program load and a UART byte out of the chip.

Run: cd test && make COCOTB_TEST_MODULES=test_host_board SIM_BUILD=sim_build/board
"""

import cocotb
from cocotb.triggers import Timer

from models.pins import SignalBit
from models.uart import UartSink
from proto_common import assemble
from vernier import Device, Transport, regs as R
from vernier.board.vernier_host import MISO_BIT, SpiBitBang
from vernier.sim import reset, start_clock

HALF_NS = 100  # SCK half period: f_clk/10 at 50 MHz, the fastest the spec allows


class BoardEngineTransport(Transport):
    """Runs SpiBitBang.steps() in simulated time (the board runs it in real time)."""

    def __init__(self, dut, half_ns=HALF_NS):
        self.dut = dut
        self.half_ns = half_ns
        self.spi = SpiBitBang(self._write, self._read)
        self.spi.idle()

    def _write(self, v):
        self.dut.ui_in.value = v

    def _read(self):
        s = str(self.dut.uo_out.value[MISO_BIT])
        assert s in ("0", "1"), f"MISO is {s}"
        return int(s) << MISO_BIT

    async def xfer(self, tx):
        for _ in self.spi.steps(bytes(tx)):
            await Timer(self.half_ns, unit="ns")
        return self.spi.rx


async def _bringup(dut):
    await start_clock(dut)
    await reset(dut)
    t = BoardEngineTransport(dut)
    await Timer(1, unit="us")
    return Device(t, check_header=True), t


@cocotb.test()
async def test_board_engine_registers(dut):
    """ID, register write/readback and a multi-register read through the engine."""
    d, _ = await _bringup(dut)
    assert await d.read1(R.ID) == R.ID_VALUE
    base = R.LANE_BASE + R.LANE_STRIDE * 2
    await d.write_reg(base, [0x1234, 0x0056])
    assert await d.read_reg(base, 2) == [0x1234, 0x0056]


@cocotb.test()
async def test_board_engine_low_bits(dut):
    """set_low_bits drives ui_in[4:0] and leaves the host pins idle."""
    d, t = await _bringup(dut)
    t.spi.set_low_bits(0x15)
    await Timer(100, unit="ns")
    assert int(dut.ui_in.value) & 0x1F == 0x15
    assert (int(dut.ui_in.value) >> 5) & 1 == 1, "CS_N must stay high"
    assert await d.read1(R.ID) == R.ID_VALUE
    assert int(dut.ui_in.value) & 0x1F == 0x15


@cocotb.test()
async def test_board_engine_load_uart(dut):
    """Load programs/uart_tx.vasm through the engine and send bytes out of uo_out[0]."""
    d, _ = await _bringup(dut)
    baud = 1_000_000
    img = assemble("uart_tx", {"BAUD": baud})
    sink = UartSink(SignalBit(dut.uo_out, 0), baud).start()
    await d.load(img)
    data = [0x55, 0x00, 0xFF, 0xA7]
    await d.txf_write(0, data)
    got = []
    for _ in data:
        f = await sink.recv(timeout_ns=100_000)
        assert not f.errors, f.errors
        got.append(f.data)
    sink.stop()
    assert got == data
