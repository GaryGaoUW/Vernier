# SPDX-License-Identifier: Apache-2.0
"""All four protocol programs in one image, running at the same time (V3).

    lane 0  uart_tx     TX  = P0  (uo_out[0])            115200 Bd
    lane 1  uart_rx     RX  = P0  (ui_in[0])             115200 Bd
    lane 2  spi_master  SCK/MOSI/CS = P1/P2/P3 (uo_out), MISO = P9 (uio[1]), mode 0
    lane 3  i2c_master  SDA = P10 (uio[2]), SCL = P11 (uio[3]), open drain, 95 kHz (program default)

The four .vasm files are concatenated and assembled as one source (vasm
assembles one file into one image; programs are laid out back to back) and
together fit the 32-word IMEM (spec 1, v1.5): 4 + 8 + 8 + 9 = 29 words
(tdc_stream would need a fifth lane; it is covered by test_tdc). Each
protocol keeps the checks of its own test module; one host SPI port serves
all four (a lock serialises the transactions).

Run: cd test && make COCOTB_TEST_MODULES=test_concurrency SIM_BUILD=sim_build/v3
"""

import random

import cocotb
from cocotb.triggers import First, ReadOnly

from models.i2c import I2cTarget
from models.pins import PortBit, SignalBit, UioBus, UioPushPull
from models.spi import SpiTarget
from models.uart import UartSink, UartSource
from proto_common import EdgeRecorder, Stopwatch, assemble, bringup, lane_clkdiv, read_program, wait_ns
from test_proto_i2c import OpenDrainMonitor, check_read_resp, check_write_resp, i2c_run, read_cmds, write_cmds
from test_proto_spi import check_sck, run_spi
from test_proto_uart import check_tx_frames, feed_tx, frame_ns, rx_bytes, rx_stream

SEED = 0xC0C0
IMEM_DEPTH = 32                  # spec 1 (v1.5)
BAUD = 115200
SPI_CLKDIV = 4
I2C_SDA = 10                     # P10 = uio[2], SCL = P11 = uio[3]
I2C_ADDR = 0x3C
PROGS = ("uart_tx", "uart_rx", "spi_master", "i2c_master")


def combined_image():
    src = "\n".join(read_program(p) for p in PROGS)
    return assemble("all4", {"BAUD": BAUD, "CLKDIV": SPI_CLKDIV, "SDA": I2C_SDA}, source=src)


class UioOeMonitor:
    """uio_oe may only ever be set on the I2C pins (the other uio pins are
    inputs: SPI MISO, unused)."""

    def __init__(self, dut, allowed_mask):
        self.dut = dut
        self.allowed = allowed_mask
        self.errors = []
        self._t = cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await First(self.dut.uio_oe.value_change)
            await ReadOnly()
            v = self.dut.uio_oe.value
            if not v.is_resolvable or int(v) & ~self.allowed:
                self.errors.append(f"uio_oe={v}")

    def stop(self):
        self._t.cancel()


@cocotb.test()
async def test_all_four_concurrent(dut):
    rng = random.Random(SEED)
    sw = Stopwatch()
    host = await bringup(dut, ui_idle={0: 1})
    bus = UioBus.get(dut)
    bus.release_all()
    await bus.clear_contention()

    img = combined_image()
    n_words = len(img["imem"])
    dut._log.info(f"combined image: {n_words} IMEM words of {IMEM_DEPTH}, enable_mask=0x{img['enable_mask']:X}")
    assert n_words <= IMEM_DEPTH and img["enable_mask"] == 0xF

    # models (UART TX sink and I2C target before load: their lines idle high
    # through the pull-up / are only sampled after the first 1)
    uart_sink = UartSink(SignalBit(dut.uo_out, 0), BAUD).start()
    i2c = I2cTarget(dut, scl_pin=I2C_SDA - 8 + 1, sda_pin=I2C_SDA - 8, address=I2C_ADDR).start()
    odm = OpenDrainMonitor(dut, (I2C_SDA - 8, I2C_SDA - 8 + 1))
    oem = UioOeMonitor(dut, (1 << (I2C_SDA - 8)) | (1 << (I2C_SDA - 8 + 1)))
    sck = EdgeRecorder(SignalBit(dut.uo_out, 1))
    uart_src = UartSource(PortBit(dut.ui_in, 0), BAUD)

    await host.load(img)
    await wait_ns(20 * 8 * SPI_CLKDIV)
    assert str(dut.uo_out.value[3]) == "1", "SPI CS not idle high after load"
    spi = SpiTarget(SignalBit(dut.uo_out, 1), SignalBit(dut.uo_out, 3), mosi=SignalBit(dut.uo_out, 2),
                    miso=UioPushPull(dut, 1), cpol=0, cpha=0, t_setup_ns=40, t_hold_ns=40).start()

    # ---- protocol tasks -------------------------------------------------
    res = {}

    tx_data = [rng.randrange(256) for _ in range(14)]
    rx_data = [rng.randrange(256) for _ in range(14)]
    spi_mosi = [rng.randrange(256) for _ in range(40)]
    spi_miso = [rng.randrange(256) for _ in range(40)]
    i2c_data = [rng.randrange(256) for _ in range(4)]

    async def uart_tx_task():
        res["tx_frames"] = await feed_tx(host, 0, tx_data, uart_sink, timeout_ns=int(6 * frame_ns(BAUD)))

    async def uart_rx_task():
        res["rx_words"] = await rx_stream(host, 1, uart_src, [(b, False) for b in rx_data], BAUD)

    async def spi_task():
        got = []
        for k in range(0, len(spi_mosi), 4):   # spread over the whole run
            got += await run_spi(dut, host, spi, 2, spi_mosi[k:k + 4], spi_miso[k:k + 4],
                                 timeout_ns=400_000, preload=False)
            await wait_ns(100_000)
        res["spi_words"] = got

    async def i2c_task():
        acks = await i2c_run(host, 3, write_cmds(I2C_ADDR, 0x08, i2c_data))
        resp = await i2c_run(host, 3, read_cmds(I2C_ADDR, 0x08, len(i2c_data)))
        res["i2c"] = (acks, resp)

    tasks = [cocotb.start_soon(t()) for t in (uart_tx_task, uart_rx_task, spi_task, i2c_task)]
    for t in tasks:
        await t
    await wait_ns(100_000)
    for m in (spi, odm, oem, sck):
        m.stop()
    i2c.stop()
    uart_sink.stop()

    # ---- checks ----------------------------------------------------------
    err, _ = check_tx_frames(uart_sink, res["tx_frames"], tx_data, BAUD, lane_clkdiv(img, 0))
    assert rx_bytes(res["rx_words"]) == rx_data, f"UART RX {[hex(w) for w in res['rx_words']]} != {rx_data}"

    assert not spi.errors, "SpiTarget errors:\n  " + "\n  ".join(spi.errors[:20])
    trs = spi.transactions
    assert len(trs) == len(spi_mosi) and all(t.bits == 8 for t in trs)
    assert [t.mosi[0] for t in trs] == spi_mosi
    assert res["spi_words"] == spi_miso
    f_sck = check_sck(sck, SPI_CLKDIV, 0, trs)

    acks, resp = res["i2c"]
    check_write_resp(acks, [I2C_ADDR << 1, 0x08] + i2c_data, [0] * (2 + len(i2c_data)), "I2C write: ")
    check_read_resp(resp, I2C_ADDR, 0x08, i2c_data, "I2C read: ")
    assert not i2c.errors, "I2cTarget errors:\n  " + "\n  ".join(i2c.errors[:20])
    assert [e[0] for e in i2c.events] == ["S", "P", "S", "Sr", "P"], i2c.events
    assert not odm.errors, odm.errors[:10]
    assert not oem.errors, oem.errors[:10]
    assert bus.contention_seen() == 0, f"uio contention 0x{bus.contention_seen():02X}"

    fstat = await host.read1(0x02)
    assert fstat & 0xF == 0, f"FSTAT=0x{fstat:04X}: RX FIFO not empty"
    await host.check_flags_clean()
    dut._log.info(f"all four concurrent ok: UART TX {len(tx_data)} B (baud err {err:+.4f} %), "
                  f"UART RX {len(rx_data)} B, SPI {len(spi_mosi)} B @ {f_sck / 1e6:.3f} MHz, "
                  f"I2C write+read {len(i2c_data)} B; {host.n_xfers} host transactions, "
                  f"sim {sw.us():.0f} us")
