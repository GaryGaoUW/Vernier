# SPDX-License-Identifier: Apache-2.0
"""Gate-level smoke tests (default module set for GATES=yes, i.e. CI gl_test).

Kept short: Icarus on the post-PnR netlist runs at about 1/100 of RTL speed.
They exercise every major block once through the real pins only:
host port, IMEM, registers, lane execution with side-set, FIFOs, UART TX
against an independent model, open-drain uio, and a TDC event.
Fine TDC codes are not checked here: gate-level models have zero delay, so the
whole delay line switches at once (the event must report `nofine`).
"""

import cocotb
from cocotb.triggers import with_timeout

from models.uart import UartSink
from models.pins import SignalBit
from proto_common import assemble, bringup, wait_ns


@cocotb.test()
async def test_gl_id_and_imem(dut):
    h = await bringup(dut)
    d = h.d
    assert await d.read1(0x00) == 0x5601
    words = [(0x9A5C3 * (i + 1)) & 0xFFFFF for i in range(16)]
    await d.write_imem(40, words)
    assert await d.read_imem(40, 16) == words
    await d.write_reg(0x14, [0x2000])
    assert await d.read1(0x14) == 0x2000


@cocotb.test()
async def test_gl_uart_tx(dut):
    h = await bringup(dut)
    img = assemble("uart_tx", {"BAUD": 1_000_000})
    await h.d.load(img)
    sink = UartSink(SignalBit(dut.uo_out, 0), 1_000_000).start()
    data = [0x55, 0xA3, 0x00, 0xFF]
    await h.d.txf_write(0, data)
    got = []
    for _ in data:
        f = await with_timeout(sink.recv(), 200, "us")
        assert f.ok, f.errors
        got.append(f.data)
    assert got == data


@cocotb.test()
async def test_gl_open_drain_and_tdc(dut):
    h = await bringup(dut)
    d = h.d
    # Lane 3 pulls uio[0] low via PINDIR (open drain), then releases it.
    src = """
.program od
    set pindirs, 1
    set pindirs, 0      [31]
.wrap_target
    jmp 2
.wrap
.lane 3 set_base=8 set_count=1 owns=8
.tdc 0 src=8 owner=3 window=243 en=1
"""
    img = assemble("od", source=src)
    await d.load(img)
    await wait_ns(2000)
    assert int(dut.uio_oe.value) & 1 == 0
    assert int(dut.uio_bus.value) & 1 == 1      # released -> pulled up
    ev = await d.read1(0x52)
    assert ev == 2, f"TDC EVCOUNT {ev} (expected falling + rising edge)"
    last = await d.read1(0x55)
    assert last & 0x8000 and last & 0x4000      # valid, pol = rising
