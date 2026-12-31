# SPDX-License-Identifier: Apache-2.0
"""Self-tests of the bus models in test/models/, against test/harness/models_tb.v.

Not part of the DUT regression (needs toplevel models_tb). Run:
    cd test/models_selftest && make        (or: cd test && make models-selftest)

The reference side is independent of the model under test:
  UART  Verilog uart_tx_stub / uart_rx_stub (harness/uart_stubs.v)
  SPI   bit-bang controller written below, from the CPOL/CPHA definition
  I2C   bit-bang controller written below, from UM10204 waveforms
Each protocol also has negative tests that must make the model report errors.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from models.i2c import I2cTarget, I2cTiming
from models.pins import PortBit, SignalBit, UioBus
from models.spi import SpiTarget
from models.uart import UartSink, UartSource

CLK_NS = 10  # 100 MHz harness clock


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.bb_uo.value = 0
    dut.bb_uio_out.value = 0
    dut.bb_uio_oe.value = 0
    dut.tx_start.value = 0
    dut.tx_bad_parity.value = 0
    dut.tx_bad_stop.value = 0
    bus = UioBus.get(dut)
    bus.release_all()
    await ClockCycles(dut.clk, 2)
    await bus.clear_contention()
    return bus


# ---------------------------------------------------------------- uio bus ---
@cocotb.test()
async def test_uio_bus_resolution(dut):
    """Truth table of uio_bus_model: 0 wins, pull-up otherwise, contention flag."""
    bus = await setup(dut)
    # (dut_oe, dut_out, ext_pull_low, ext_drive) -> (bus, contention)
    cases = [
        (0, 0, 0, None, 1, 0),  # nobody drives: pull-up
        (1, 1, 0, None, 1, 0),
        (1, 0, 0, None, 0, 0),
        (0, 0, 1, None, 0, 0),
        (1, 0, 1, None, 0, 0),  # both low: fine
        (1, 1, 1, None, 0, 1),  # DUT 1 vs external pull-low
        (0, 0, 0, 1, 1, 0),
        (0, 0, 0, 0, 0, 0),
        (1, 0, 0, 1, 0, 1),     # DUT 0 vs ext push-pull 1
        (1, 1, 0, 0, 0, 1),     # DUT 1 vs ext push-pull 0
    ]
    for pin in (0, 5):
        for oe, out, pl, drv, exp_bus, exp_c in cases:
            bus.release_all()
            dut.bb_uio_oe.value = oe << pin
            dut.bb_uio_out.value = out << pin
            bus.pull_low(pin, bool(pl))
            bus.drive(pin, drv)
            await Timer(1, unit="ns")
            got = bus.read(pin)
            c = str(dut.uio_contention.value)[7 - pin]
            assert got == str(exp_bus), f"pin {pin} case {(oe, out, pl, drv)}: bus {got}"
            assert c == str(exp_c), f"pin {pin} case {(oe, out, pl, drv)}: contention {c}"
    assert bus.contention_seen() == 0b100001, f"sticky = {bus.contention_seen():08b}"
    bus.release_all()
    dut.bb_uio_oe.value = 0
    await bus.clear_contention()
    assert bus.contention_seen() == 0


# ------------------------------------------------------------------- UART ---
async def stub_send(dut, data):
    await RisingEdge(dut.clk)
    dut.tx_data.value = data
    dut.tx_start.value = 1
    await RisingEdge(dut.clk)
    dut.tx_start.value = 0
    await RisingEdge(dut.clk)
    while int(dut.tx_busy.value):
        await RisingEdge(dut.clk)


def cfg_uart(dut, nbits, parity, stop, div, rx_div=None):
    dut.cfg_nbits.value = nbits
    dut.cfg_parity.value = {"none": 0, "even": 1, "odd": 2}[parity]
    dut.cfg_stop2.value = 1 if stop == 2 else 0
    dut.cfg_div.value = div
    dut.cfg_rx_div.value = rx_div or div


UART_CFGS = [(8, "none", 1), (7, "even", 1), (8, "odd", 2), (5, "none", 2), (6, "odd", 1)]


@cocotb.test()
async def test_uart_sink_vs_tx_stub(dut):
    """UartSink decodes the Verilog TX for all formats; measured baud matches the divider."""
    await setup(dut)
    div = 868  # 100 MHz / 868 = 115207.4 baud
    for nbits, parity, stop in UART_CFGS:
        cfg_uart(dut, nbits, parity, stop, div)
        sink = UartSink(SignalBit(dut.uo_out, 0), 115200, nbits, parity, stop).start()
        data = [0x55, 0x00, 0xFF, 0xA3, 0x1E]
        for d in data:
            await stub_send(dut, d)
        frames = [await sink.recv(timeout_ns=1e6) for _ in data]
        sink.stop()
        mask = (1 << nbits) - 1
        assert [f.data for f in frames] == [d & mask for d in data], (nbits, parity, stop)
        assert all(f.ok for f in frames), [f.errors for f in frames]
        if parity != "none":
            assert all(f.parity_ok for f in frames)
        exp = (100e6 / div / 115200 - 1) * 100
        err = sink.baud_error_pct()
        assert abs(err - exp) < 0.02, f"baud error {err:.4f} % vs expected {exp:.4f} %"
        dut._log.info(f"{nbits}{parity[0].upper()}{stop}: baud error {err:+.4f} % (expected {exp:+.4f} %)")


@cocotb.test()
async def test_uart_sink_detects_errors(dut):
    """Wrong parity and a 0 stop bit are reported (negative test)."""
    await setup(dut)
    cfg_uart(dut, 8, "even", 1, 868)
    sink = UartSink(SignalBit(dut.uo_out, 0), 115200, 8, "even", 1).start()
    dut.tx_bad_parity.value = 1
    await stub_send(dut, 0x5A)
    f = await sink.recv(timeout_ns=1e6)
    assert f.parity_ok is False and any("parity" in e for e in f.errors), f.errors
    dut.tx_bad_parity.value = 0
    dut.tx_bad_stop.value = 1
    await stub_send(dut, 0x5A)
    dut.tx_bad_stop.value = 0
    f = await sink.recv(timeout_ns=1e6)
    assert f.framing_ok is False and any("framing" in e for e in f.errors), f.errors
    await ClockCycles(dut.clk, 2000)
    await stub_send(dut, 0x3C)
    f = await sink.recv(timeout_ns=1e6)
    assert f.ok and f.data == 0x3C, f
    sink.stop()


@cocotb.test()
async def test_uart_sink_measures_baud_error(dut):
    """TX 3.5 % slow: data still decodes, measured error matches the divider."""
    await setup(dut)
    div = 900  # 111111 baud vs nominal 115200
    cfg_uart(dut, 8, "none", 1, div)
    sink = UartSink(SignalBit(dut.uo_out, 0), 115200).start()
    for d in (0x55, 0x0F, 0x81):
        await stub_send(dut, d)
    frames = [await sink.recv(timeout_ns=1e6) for _ in range(3)]
    sink.stop()
    assert [f.data for f in frames] == [0x55, 0x0F, 0x81]
    exp = (100e6 / div / 115200 - 1) * 100
    err = sink.baud_error_pct()
    assert abs(err - exp) < 0.02, f"{err:.4f} vs {exp:.4f}"
    dut._log.info(f"measured baud error {err:+.4f} % (expected {exp:+.4f} %)")


@cocotb.test()
async def test_uart_sink_rejects_large_baud_error(dut):
    """TX 10 % slow: a nominal-rate receiver must see framing/data errors (negative test)."""
    await setup(dut)
    cfg_uart(dut, 8, "none", 1, 955)  # 104712 baud, -9.1 %
    sink = UartSink(SignalBit(dut.uo_out, 0), 115200).start()
    for d in (0x00, 0x00):
        await stub_send(dut, d)
    await ClockCycles(dut.clk, 2000)
    sink.stop()
    assert sink.frames and any(not f.ok or f.data != 0 for f in sink.frames), sink.frames


@cocotb.test()
async def test_uart_source_vs_rx_stub(dut):
    """UartSource frames are decoded by the Verilog RX for all formats; error injection works."""
    await setup(dut)
    src = UartSource(PortBit(dut.ui_in, 0), 115200)  # line idle high
    await Timer(200, unit="us")  # let the RX stub finish frames from earlier tests
    p0, f0 = int(dut.rx_parity_errs.value), int(dut.rx_frame_errs.value)
    for nbits, parity, stop in UART_CFGS:
        cfg_uart(dut, nbits, parity, stop, 868)
        src = UartSource(PortBit(dut.ui_in, 0), 115200, nbits, parity, stop)
        mask = (1 << nbits) - 1
        for d in (0xA5, 0x3C, 0xFF, 0x00):
            c0 = int(dut.rx_count.value)
            await src.send(d)
            await ClockCycles(dut.clk, 10)
            assert int(dut.rx_count.value) == c0 + 1
            assert int(dut.rx_data.value) & mask == d & mask, (nbits, parity, stop, d)
        assert int(dut.rx_parity_errs.value) == p0 and int(dut.rx_frame_errs.value) == f0
    # negative: parity / framing error injection
    cfg_uart(dut, 8, "odd", 1, 868)
    src = UartSource(PortBit(dut.ui_in, 0), 115200, 8, "odd", 1)
    await src.send(0x12, parity_error=True)
    await ClockCycles(dut.clk, 10)
    assert int(dut.rx_parity_errs.value) == p0 + 1
    await src.send(0x12, framing_error=True)
    await Timer(50, unit="us")
    assert int(dut.rx_frame_errs.value) == f0 + 1


@cocotb.test()
async def test_uart_loopback_baud_skew(dut):
    """UartSource with +2 % skew -> UartSink measures +2 %."""
    await setup(dut)
    src = UartSource(PortBit(dut.ui_in, 0), 1_000_000, baud_error_pct=2.0)
    sink = UartSink(SignalBit(dut.uo_out, 1), 1_000_000).start()
    await Timer(5, unit="us")
    data = list(range(0, 256, 17))
    await src.send(data)
    got = await sink.recv_bytes(len(data), timeout_ns=1e5)
    sink.stop()
    assert got == data
    err = sink.baud_error_pct()
    assert abs(err - 2.0) < 0.01, err


# -------------------------------------------------------------------- SPI ---
SCLK, MOSI, CSN = 2, 3, 4
MISO_UI = 2


class BitBangSpi:
    """SPI controller from the mode definition: CPHA=0 sets data before the
    leading edge and samples on it; CPHA=1 sets data after the leading edge
    and samples on the trailing edge."""

    def __init__(self, dut, cpol, cpha, msb_first=True, bits=8, half_ns=50):
        self.dut, self.cpol, self.cpha = dut, cpol, cpha
        self.msb_first, self.bits, self.half = msb_first, bits, half_ns
        self.uo = 0

    def _set(self, bit, v):
        self.uo = (self.uo & ~(1 << bit)) | (int(v) << bit)
        self.dut.bb_uo.value = self.uo

    def _miso(self):
        s = str(self.dut.ui_in.value)[7 - MISO_UI]
        return 1 if s == "1" else 0

    async def idle(self):
        self._set(CSN, 1)
        self._set(SCLK, self.cpol)
        await Timer(self.half, unit="ns")

    async def xfer(self, words, cut_after_bits=None, same_step_mosi=False):
        h = self.half
        await self.idle()
        self._set(CSN, 0)
        await Timer(h, unit="ns")
        rx, nbit = [], 0
        for w in words:
            r = 0
            for i in range(self.bits):
                if cut_after_bits is not None and nbit == cut_after_bits:
                    self._set(CSN, 1)
                    await Timer(h, unit="ns")
                    return rx
                pos = (self.bits - 1 - i) if self.msb_first else i
                b = (w >> pos) & 1
                if self.cpha == 0:
                    if not same_step_mosi:
                        self._set(MOSI, b)
                    await Timer(h, unit="ns")
                    if same_step_mosi:
                        self._set(MOSI, b)  # same time step as the sample edge
                    self._set(SCLK, 1 - self.cpol)  # leading: sample
                    r |= self._miso() << pos
                    await Timer(h, unit="ns")
                    self._set(SCLK, self.cpol)      # trailing: shift
                else:
                    self._set(SCLK, 1 - self.cpol)  # leading: shift
                    await Timer(h // 4, unit="ns")
                    self._set(MOSI, b)
                    await Timer(h - h // 4, unit="ns")
                    self._set(SCLK, self.cpol)      # trailing: sample
                    r |= self._miso() << pos
                    await Timer(h, unit="ns")
                nbit += 1
            rx.append(r)
        await Timer(h, unit="ns")
        self._set(CSN, 1)
        await Timer(h, unit="ns")
        return rx


def make_target(dut, cpol, cpha, msb_first=True, bits=8, **kw):
    return SpiTarget(
        sclk=SignalBit(dut.uo_out, SCLK), cs=SignalBit(dut.uo_out, CSN),
        mosi=SignalBit(dut.uo_out, MOSI), miso=PortBit(dut.ui_in, MISO_UI),
        cpol=cpol, cpha=cpha, msb_first=msb_first, word_bits=bits, **kw).start()


@cocotb.test()
async def test_spi_target_all_modes(dut):
    """All 4 modes x MSB/LSB first, plus 16-bit words: MOSI and MISO data match, no errors."""
    await setup(dut)
    cases = [(m >> 1, m & 1, msb, 8) for m in range(4) for msb in (True, False)]
    cases += [(0, 0, True, 16), (1, 1, False, 16)]
    for cpol, cpha, msb, bits in cases:
        m = BitBangSpi(dut, cpol, cpha, msb, bits)
        await m.idle()
        mask = (1 << bits) - 1
        tx = [0x5A3C & mask, 0xC396 & mask, 0x0181 & mask]
        resp = [0xA5F0 & mask, 0x3C0F & mask, 0x7E81 & mask]
        t = make_target(dut, cpol, cpha, msb, bits)
        t.queue_tx(resp)
        await Timer(100, unit="ns")
        rx = await m.xfer(tx)
        tr = await t.wait_transaction(timeout_ns=1e5)
        t.stop()
        tag = f"mode {2 * cpol + cpha} {'MSB' if msb else 'LSB'} {bits}b"
        assert tr.mosi == tx, f"{tag}: target got {tr.mosi}"
        assert rx == resp, f"{tag}: controller got {rx}"
        assert tr.miso == resp, f"{tag}: miso log {tr.miso}"
        assert not t.errors, f"{tag}: {t.errors}"


@cocotb.test()
async def test_spi_target_queue_across_frames(dut):
    """CPHA=0: the word whose first bit was put out on the last edge goes to the next frame."""
    await setup(dut)
    m = BitBangSpi(dut, 0, 0)
    await m.idle()
    t = make_target(dut, 0, 0)
    t.queue_tx([0x11, 0x22])
    await Timer(100, unit="ns")
    assert await m.xfer([0x00]) == [0x11]
    assert await m.xfer([0x00]) == [0x22]
    assert await m.xfer([0x00]) == [0xFF]  # fill
    t.stop()
    assert not t.errors, t.errors


@cocotb.test()
async def test_spi_target_detects_errors(dut):
    """Negative tests: partial word at CS release, SCLK not idle at CS, zero setup."""
    await setup(dut)
    # partial word
    m = BitBangSpi(dut, 0, 0)
    await m.idle()
    t = make_target(dut, 0, 0)
    await m.xfer([0xFF], cut_after_bits=5)
    await Timer(100, unit="ns")
    t.stop()
    assert any("not a multiple" in e for e in t.errors), t.errors

    # controller in mode 0 (SCLK idle low), target expects mode 3 (idle high)
    m = BitBangSpi(dut, 0, 0)
    await m.idle()
    t = make_target(dut, 1, 1)
    await m.xfer([0xA5])
    t.stop()
    assert any("idle level" in e for e in t.errors), t.errors

    # MOSI changes in the same time step as the sample edge
    m = BitBangSpi(dut, 0, 0)
    await m.idle()
    t = make_target(dut, 0, 0)
    await m.xfer([0x5A], same_step_mosi=True)
    t.stop()
    assert any("same time step as the sample edge" in e for e in t.errors), t.errors

    # explicit setup requirement larger than the controller provides (75 ns < 80 ns)
    m = BitBangSpi(dut, 0, 1, half_ns=100)
    await m.idle()
    t = make_target(dut, 0, 1, t_setup_ns=80)
    await m.xfer([0x5A])
    t.stop()
    assert any("setup violation" in e for e in t.errors), t.errors


# -------------------------------------------------------------------- I2C ---
SCL, SDA = 0, 1


class BitBangI2c:
    """I2C controller, open-drain on bb_uio_oe (bb_uio_out stays 0).

    Timing per bit: SDA changes `hold` after SCL falls, SCL is low for `t_low`
    and high for `t_high`; waits while a target stretches SCL."""

    def __init__(self, dut, t_low=5300, t_high=4700, hold=300, setup=None):
        self.dut = dut
        self.t_low, self.t_high, self.hold = t_low, t_high, hold
        self.setup = setup  # if set: SDA changes `setup` ns before SCL rises
        self.oe = 0
        self.stretch_ns = 0.0
        self.bus = UioBus.get(dut)

    def _line(self, pin, v):  # v=0 pull low, v=1 release
        self.oe = (self.oe | (1 << pin)) if v == 0 else (self.oe & ~(1 << pin))
        self.dut.bb_uio_oe.value = self.oe

    async def _release_scl(self):
        self._line(SCL, 1)
        await Timer(1, unit="ns")
        t0 = cocotb.utils.get_sim_time(unit="ns")
        while self.bus.read(SCL) != "1":
            await self.dut.uio_bus.value_change
        self.stretch_ns += cocotb.utils.get_sim_time(unit="ns") - t0

    async def start(self):
        self._line(SDA, 1)
        self._line(SCL, 1)
        await Timer(self.t_low, unit="ns")
        self._line(SDA, 0)
        await Timer(self.t_high, unit="ns")
        self._line(SCL, 0)

    async def rep_start(self):
        await Timer(self.hold, unit="ns")
        self._line(SDA, 1)
        await Timer(self.t_low - self.hold, unit="ns")
        await self._release_scl()
        await Timer(self.t_high, unit="ns")
        self._line(SDA, 0)
        await Timer(self.t_high, unit="ns")
        self._line(SCL, 0)

    async def stop(self):
        await Timer(self.hold, unit="ns")
        self._line(SDA, 0)
        await Timer(self.t_low - self.hold, unit="ns")
        await self._release_scl()
        await Timer(self.t_high, unit="ns")
        self._line(SDA, 1)
        await Timer(self.t_low, unit="ns")

    async def bit(self, b, glitch=False):
        """Send bit b (1 = release) and return the SDA value sampled mid-high."""
        if self.setup is None:
            await Timer(self.hold, unit="ns")
            self._line(SDA, b)
            await Timer(self.t_low - self.hold, unit="ns")
        else:
            await Timer(self.t_low - self.setup, unit="ns")
            self._line(SDA, b)
            await Timer(self.setup, unit="ns")
        await self._release_scl()
        await Timer(self.t_high // 2, unit="ns")
        v = 1 if self.bus.read(SDA) == "1" else 0
        if glitch:  # illegal: toggle SDA while SCL is high
            self._line(SDA, 1 - b)
            await Timer(100, unit="ns")
            self._line(SDA, b)
        await Timer(self.t_high - self.t_high // 2, unit="ns")
        self._line(SCL, 0)
        return v

    async def write_byte(self, byte, glitch_bit=None):
        for i in range(8):
            await self.bit((byte >> (7 - i)) & 1, glitch=(glitch_bit == i))
        return await self.bit(1)  # ACK slot: 0 = ACK

    async def read_byte(self, ack):
        v = 0
        for _ in range(8):
            v = (v << 1) | await self.bit(1)
        await self.bit(0 if ack else 1)
        return v


@cocotb.test()
async def test_i2c_write_then_read(dut):
    """Register write, then pointer write + Sr + read; all ACKed, no timing errors."""
    await setup(dut)
    t = I2cTarget(dut, SCL, SDA, 0x50).start()
    m = BitBangI2c(dut)
    await m.start()
    acks = [await m.write_byte(0x50 << 1), await m.write_byte(0x10),
            await m.write_byte(0xDE), await m.write_byte(0xAD)]
    await m.stop()
    assert acks == [0, 0, 0, 0], acks
    assert t.regs[0x10:0x12] == bytearray([0xDE, 0xAD])

    await m.start()
    assert await m.write_byte(0x50 << 1) == 0
    assert await m.write_byte(0x10) == 0
    await m.rep_start()
    assert await m.write_byte((0x50 << 1) | 1) == 0
    got = [await m.read_byte(ack=True), await m.read_byte(ack=False)]
    await m.stop()
    t.stop()
    assert got == [0xDE, 0xAD], [hex(x) for x in got]
    assert [e[0] for e in t.events] == ["S", "P", "S", "Sr", "P"], t.events
    assert [(x.address, x.rw, x.acked, x.data) for x in t.transactions] == [
        (0x50, 0, True, [0x10, 0xDE, 0xAD]), (0x50, 0, True, [0x10]), (0x50, 1, True, [0xDE, 0xAD])]
    assert not t.errors, t.errors
    assert UioBus.get(dut).contention_seen() == 0


@cocotb.test()
async def test_i2c_nack_wrong_address(dut):
    """Wrong address -> NACK, following bytes ignored (negative test)."""
    await setup(dut)
    t = I2cTarget(dut, SCL, SDA, 0x50).start()
    m = BitBangI2c(dut)
    await m.start()
    assert await m.write_byte(0x51 << 1) == 1
    assert await m.write_byte(0x00) == 1
    assert await m.write_byte(0x77) == 1
    await m.stop()
    t.stop()
    assert t.regs[0] == 0
    assert t.transactions[0].acked is False and t.transactions[0].address == 0x51
    assert not t.errors, t.errors


@cocotb.test()
async def test_i2c_clock_stretching(dut):
    """Target stretches SCL 20 us after each ACK; the controller waits for it."""
    await setup(dut)
    t = I2cTarget(dut, SCL, SDA, 0x2A, stretch_ns=20000).start()
    m = BitBangI2c(dut)
    await m.start()
    acks = [await m.write_byte(0x2A << 1), await m.write_byte(0x05), await m.write_byte(0x99)]
    await m.stop()
    t.stop()
    assert acks == [0, 0, 0]
    assert t.regs[5] == 0x99
    assert t.stretches == 3, t.stretches
    # each stretch starts at the SCL fall; the controller releases SCL after
    # t_low, so it waits about 20 us - t_low per stretch
    assert m.stretch_ns > 3 * (20000 - m.t_low - 500), m.stretch_ns
    assert not t.errors, t.errors


@cocotb.test()
async def test_i2c_detects_illegal_sda_change(dut):
    """SDA toggled while SCL is high in the middle of a byte is flagged (negative test)."""
    await setup(dut)
    t = I2cTarget(dut, SCL, SDA, 0x50).start()
    m = BitBangI2c(dut)
    await m.start()
    await m.write_byte(0x50 << 1)
    await m.write_byte(0x10, glitch_bit=3)
    await m.stop()
    t.stop()
    assert any("inside a byte" in e for e in t.errors), t.errors


@cocotb.test()
async def test_i2c_detects_timing_violations(dut):
    """Fast-mode target: SDA 50 ns before SCL rise violates tSU;DAT = 100 ns;
    standard-mode target: tLOW 1.6 us < 4.7 us (negative tests)."""
    await setup(dut)
    t = I2cTarget(dut, SCL, SDA, 0x50, timing=I2cTiming.fast()).start()
    m = BitBangI2c(dut, t_low=1600, t_high=900, setup=50)
    await m.start()
    await m.write_byte(0x50 << 1)
    await m.stop()
    t.stop()
    assert any("tSU;DAT" in e for e in t.errors), t.errors

    t = I2cTarget(dut, SCL, SDA, 0x50, timing=I2cTiming.standard()).start()
    m = BitBangI2c(dut, t_low=1600, t_high=900, hold=100)
    await m.start()
    await m.write_byte(0x50 << 1)
    await m.stop()
    t.stop()
    assert any("tLOW" in e for e in t.errors), t.errors
    # the same controller is fine for a fast-mode target
    t = I2cTarget(dut, SCL, SDA, 0x50, timing=I2cTiming.fast()).start()
    await m.start()
    assert await m.write_byte(0x50 << 1) == 0
    await m.stop()
    t.stop()
    assert not t.errors, t.errors


@cocotb.test()
async def test_i2c_contention_flag(dut):
    """Controller drives SDA push-pull high during the target's ACK -> contention seen."""
    bus = await setup(dut)
    t = I2cTarget(dut, SCL, SDA, 0x50).start()
    m = BitBangI2c(dut)
    await m.start()
    for i in range(8):
        await m.bit((0xA0 >> (7 - i)) & 1)
    # ACK slot, but push-pull drive 1 instead of releasing
    await Timer(m.hold, unit="ns")
    dut.bb_uio_out.value = 1 << SDA
    m._line(SDA, 0)  # oe = 1 with out = 1
    await Timer(m.t_low, unit="ns")
    await m._release_scl()
    await Timer(m.t_high, unit="ns")
    m._line(SCL, 0)
    dut.bb_uio_out.value = 0
    m._line(SDA, 1)
    await m.stop()
    t.stop()
    assert bus.contention_seen() & (1 << SDA), f"{bus.contention_seen():08b}"
    assert not bus.contention_seen() & (1 << SCL)
