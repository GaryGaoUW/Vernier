# SPDX-License-Identifier: Apache-2.0
"""End-to-end UART tests (V3): programs/uart_tx.vasm and programs/uart_rx.vasm,
assembled with tools/vasm.py, loaded through the host SPI port, checked with
the independent models in test/models/uart.py.

Checks come from asynchronous-serial framing (8N1, LSB first, idle 1, start 0,
stop 1) and the receiver model's mid-bit sampling, not from the RTL.

Baud sweep (test_uart_sweep_tx / test_uart_sweep_rx): SWEEP_CI by default,
SWEEP_FULL with UART_SWEEP=full (adds the slow rates, ~1 min more wall clock),
or UART_SWEEP=<baud>,<baud>,... for a custom list.

Run: cd test && make COCOTB_TEST_MODULES=test_proto_uart SIM_BUILD=sim_build/v3
"""

import os
import random

import cocotb
from cocotb.triggers import RisingEdge, SimTimeoutError, with_timeout

from models.pins import PortBit, SignalBit, VectorWriter
from models.uart import UartSink, UartSource
from proto_common import Stopwatch, assemble, bringup, lane_clkdiv, now_ns, read_program, wait_ns

SEED = 0x0A27
TX_LANE = 0   # defaults in programs/uart_tx.vasm
RX_LANE = 1   # defaults in programs/uart_rx.vasm

# (baud, bytes) — 9600 kept short to bound simulation time
BAUDS = [(9600, 3), (115200, 12), (1_000_000, 24)]

MAX_TX_BAUD_ERR_PCT = 2.0

# Baud sweep at 50 MHz: (baud, bytes). 3.125 Mbaud is CLKDIV 2.0 (16 clk per
# bit), 1.5 Mbaud has the largest fractional-divider rounding (FRAC 43/256).
SWEEP_FULL = [(9600, 2), (19200, 3), (57600, 4), (115200, 6), (230400, 8), (460800, 8),
              (921600, 10), (1_000_000, 10), (1_500_000, 10), (2_000_000, 10), (3_125_000, 10)]
SWEEP_CI = [(57600, 3), (230400, 6), (921600, 8), (1_500_000, 8), (3_125_000, 8)]
MAX_EDGE_DEV_PCT = 5.0       # TX: each edge within 5 % of a bit of its ideal position
# TX: measured baud error within one clk per frame (20 ns / 10 bits) of the
# CLKDIV prediction; the fractional divider moves single edges by 1 clk.
def max_div_dev_pct(baud):
    return max(0.05, 100 * 20e-9 * baud / 10)
RX_SKEW_PCT = 2.0            # RX: also receive with the source 2 % slow and 2 % fast


def sweep_rates():
    """UART_SWEEP: unset = SWEEP_CI, 'full' = SWEEP_FULL, or a comma list of
    baud rates (8 bytes each)."""
    v = os.environ.get("UART_SWEEP", "").strip().lower()
    if v == "full":
        return SWEEP_FULL
    if v:
        return [(int(float(b)), 8) for b in v.split(",")]
    return SWEEP_CI


async def clk_align(dut, first):
    """proto_common.bringup starts a new Clock on every call. Several Clocks on
    one signal whose start times are not a multiple of the period add extra clk
    edges (seen with the 3rd bringup of one test). The sweep tests therefore
    call bringup again only at a rising clk edge, so all Clocks have the same
    phase. ``first``: no clock is running yet in this test."""
    if not first:
        await RisingEdge(dut.clk)


def divider_error_pct(baud, clkdiv):
    """Lane baud error from CLKDIV quantisation (8 ticks per bit), + = fast."""
    return 50e6 / (8 * clkdiv) / baud * 100 - 100


def edge_deviation_pct(frames, baud):
    """Largest |t_edge - k*T| over all edges of all frames, in % of a bit
    (k = nearest bit boundary after the start edge, T = 1/baud)."""
    T = 1e12 / baud
    dev = 0.0
    for f in frames:
        for dt in f.edges_ps:
            k = round(dt / T)
            dev = max(dev, abs(dt - k * T) / T * 100)
    return dev


def frame_ns(baud):
    return 10 * 1e9 / baud


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
async def feed_tx(host, lane, data, sink, timeout_ns):
    """Keep lane's TX FIFO non-empty: 4 words up front, then one more word
    per received frame (so frames go back-to-back). Returns received frames."""
    frames = []
    k = min(4, len(data))
    await host.txf_write(lane, data[:k])
    for i in range(len(data)):
        f = await sink.recv(timeout_ns=timeout_ns)
        frames.append(f)
        if k < len(data):
            await host.txf_write(lane, data[k])
            k += 1
    return frames


def check_tx_frames(sink, frames, data, baud, clkdiv):
    got = [f.data for f in frames]
    errs = [(i, f.errors) for i, f in enumerate(frames) if f.errors]
    assert not errs, f"{baud} Bd: frame errors {errs}"
    assert got == data, f"{baud} Bd: sent {[hex(b) for b in data]}, line carried {[hex(b) if b is not None else None for b in got]}"
    assert sink.glitches == 0, f"{baud} Bd: {sink.glitches} start-bit glitches on the line"
    err = sink.baud_error_pct()
    assert err is not None
    expected = (baud * 8 * clkdiv / 50e6) ** -1 * 100 - 100  # divider quantisation
    assert abs(err) <= MAX_TX_BAUD_ERR_PCT, f"{baud} Bd: measured baud error {err:+.3f} % > {MAX_TX_BAUD_ERR_PCT} %"
    return err, expected


async def rx_stream(host, lane, src, items, baud, gap_bits=0.0):
    """Send ``items`` = [(byte, framing_error)] back-to-back on ``src`` while a
    host task pops the RX FIFO. A word is popped only after its frame has
    completely left the source plus one bit time (the program pushes at the
    middle of the stop bit), so a missing word shows up as RXUNF / a wrong
    value instead of being waited for. Returns the popped words."""
    bit_ns = 1e9 / baud
    ready = []          # times (ns) after which one more good word must be in the FIFO
    done = {"v": False}

    async def sender():
        for b, ferr in items:
            await src.send(b, framing_error=ferr, gap_bits=(1.0 if ferr else gap_bits))
            if not ferr:
                ready.append(now_ns() + bit_ns)
        done["v"] = True

    n_good = sum(1 for _, ferr in items if not ferr)
    s = cocotb.start_soon(sender())
    words = []
    t_limit = now_ns() + (len(items) + 4) * frame_ns(baud) * 1.1 + 200_000
    while len(words) < n_good:
        avail = sum(1 for t in ready if t <= now_ns()) - len(words)
        if avail > 0:
            words += await host.rxf_read(lane, min(avail, 4))
        else:
            assert now_ns() < t_limit, f"timeout: {len(words)}/{n_good} words"
            await wait_ns(min(bit_ns, 2000))
    await with_timeout(s, int(2 * frame_ns(baud) + 100_000), "ns")
    return words


def rx_bytes(words):
    # programs/uart_rx.vasm: received byte in bits [15:8]
    return [(w >> 8) & 0xFF for w in words]


async def load_rx(dut, baud):
    host = await bringup(dut, ui_idle={0: 1})
    img = assemble("uart_rx", {"BAUD": baud})
    await host.load(img)
    return host, img


# ---------------------------------------------------------------------------
# UART TX
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_uart_tx_bauds(dut):
    """uart_tx on lane 0 / uo_out[0] at 9600, 115200 and 1M baud: random
    bytes, back-to-back frames, framing, value, measured baud error <= 2 %."""
    rng = random.Random(SEED)
    report = []
    for baud, n in BAUDS:
        sw = Stopwatch()
        host = await bringup(dut)
        img = assemble("uart_tx", {"BAUD": baud})
        clkdiv = lane_clkdiv(img, TX_LANE)
        sink = UartSink(SignalBit(dut.uo_out, 0), baud).start()
        await host.load(img)
        data = [rng.randrange(256) for _ in range(n)]
        if n >= 3:
            data[0], data[1] = 0x00, 0xFF
        frames = await feed_tx(host, TX_LANE, data, sink, timeout_ns=int(3 * frame_ns(baud) + 100_000))
        err, exp = check_tx_frames(sink, frames, data, baud, clkdiv)
        # back-to-back: start edges exactly 10 bits apart (+-1 clk of divider jitter)
        gaps = [(b.t_start_ps - a.t_start_ps) / 1000 for a, b in zip(frames, frames[1:])]
        if gaps:
            ideal = 10 * 8 * clkdiv * 20
            assert all(abs(g - ideal) <= 20 for g in gaps), f"{baud} Bd: frame spacing {gaps} ns, ideal {ideal}"
        # idle line high after the last frame
        await wait_ns(2 * 1e9 / baud)
        assert str(dut.uo_out.value[0]) == "1", "TX line not idle high after the last frame"
        await host.check_flags_clean(f"{baud} Bd: ")
        sink.stop()
        report.append(f"{baud} Bd: {n} bytes ok, measured baud error {err:+.4f} % "
                      f"(divider {clkdiv:.5f} predicts {exp:+.4f} %), sim {sw.us():.0f} us")
    for r in report:
        dut._log.info(r)


# ---------------------------------------------------------------------------
# UART RX
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_uart_rx_bauds(dut):
    """uart_rx on lane 1 / ui_in[0]: UartSource drives random bytes back-to-back
    at 9600, 115200 and 1M baud; bytes come back via RXF_READ."""
    rng = random.Random(SEED + 1)
    for baud, n in BAUDS:
        sw = Stopwatch()
        host, _ = await load_rx(dut, baud)
        src = UartSource(PortBit(dut.ui_in, 0), baud)
        data = [rng.randrange(256) for _ in range(n)]
        if n >= 3:
            data[0], data[1] = 0x00, 0xFF
        words = await rx_stream(host, RX_LANE, src, [(b, False) for b in data], baud)
        assert rx_bytes(words) == data, f"{baud} Bd: sent {[hex(b) for b in data]} got {[hex(w) for w in words]}"
        assert await host.rx_empty(RX_LANE), f"{baud} Bd: extra words in RX FIFO"
        await host.check_flags_clean(f"{baud} Bd: ")
        dut._log.info(f"RX {baud} Bd: {n} bytes ok, sim {sw.us():.0f} us")


@cocotb.test()
async def test_uart_rx_baud_tolerance(dut):
    """Transmitter off by -3 % and +3 % against the program's nominal rate;
    frames back-to-back. 115200 and 1M baud."""
    rng = random.Random(SEED + 2)
    for baud in (115200, 1_000_000):
        for err in (-3.0, +3.0):
            host, _ = await load_rx(dut, baud)
            src = UartSource(PortBit(dut.ui_in, 0), baud, baud_error_pct=err)
            data = [rng.randrange(256) for _ in range(10)]
            data[0], data[1] = 0x55, 0xAA
            words = await rx_stream(host, RX_LANE, src, [(b, False) for b in data], baud)
            assert rx_bytes(words) == data, (f"{baud} Bd {err:+} %: sent {[hex(b) for b in data]} "
                                             f"got {[hex(w) for w in words]}")
            assert await host.rx_empty(RX_LANE), f"{baud} Bd {err:+} %: extra words"
            await host.check_flags_clean(f"{baud} Bd {err:+} %: ")
            dut._log.info(f"RX {baud} Bd {err:+} %: {len(data)} back-to-back bytes ok")


@cocotb.test()
async def test_uart_rx_baud_tolerance_gapped(dut):
    """Same +-3 % skew with one idle bit between frames (receiver resync per
    frame only, no back-to-back dead-time effect)."""
    rng = random.Random(SEED + 5)
    for baud in (115200, 1_000_000):
        for err in (-3.0, +3.0):
            host, _ = await load_rx(dut, baud)
            src = UartSource(PortBit(dut.ui_in, 0), baud, baud_error_pct=err)
            data = [rng.randrange(256) for _ in range(6)]
            words = await rx_stream(host, RX_LANE, src, [(b, False) for b in data], baud, gap_bits=1.0)
            assert rx_bytes(words) == data, (f"{baud} Bd {err:+} % gapped: sent {[hex(b) for b in data]} "
                                             f"got {[hex(w) for w in words]}")
            assert await host.rx_empty(RX_LANE)
            await host.check_flags_clean(f"{baud} Bd {err:+} % gapped: ")


@cocotb.test()
async def test_uart_rx_framing_error(dut):
    """Frames whose stop bit is 0 are dropped; the receiver resyncs on the next
    start bit. Bad frames are followed by one idle bit (without it the line
    never returns to idle)."""
    rng = random.Random(SEED + 3)
    for baud in (115200, 1_000_000):
        host, _ = await load_rx(dut, baud)
        src = UartSource(PortBit(dut.ui_in, 0), baud)
        items = []
        for i in range(12):
            items.append((rng.randrange(256), i in (1, 4, 5, 10)))
        words = await rx_stream(host, RX_LANE, src, items, baud)
        good = [b for b, ferr in items if not ferr]
        assert rx_bytes(words) == good, (f"{baud} Bd: expected only good frames {[hex(b) for b in good]}, "
                                         f"got {[hex(w) for w in words]}")
        await wait_ns(3 * frame_ns(baud))
        assert await host.rx_empty(RX_LANE), f"{baud} Bd: a framing-error frame was pushed"
        await host.check_flags_clean(f"{baud} Bd: ")


@cocotb.test()
async def test_uart_rx_fifo_full_then_drain(dut):
    """4 back-to-back frames with no host reads fill the 4-deep RX FIFO; all 4
    are then read back in one RXF_READ."""
    host, _ = await load_rx(dut, 1_000_000)
    src = UartSource(PortBit(dut.ui_in, 0), 1_000_000)
    data = [0x00, 0xFF, 0x5A, 0xC3]
    await src.send(data)
    await wait_ns(2000)
    fstat = await host.read1(0x02)
    assert host.rx_full(fstat, RX_LANE), f"FSTAT=0x{fstat:04X}: RX FIFO of lane {RX_LANE} not full"
    words = await host.rxf_read(RX_LANE, 4)
    assert rx_bytes(words) == data, [hex(w) for w in words]
    assert await host.rx_empty(RX_LANE)
    await host.check_flags_clean()


# ---------------------------------------------------------------------------
# Loopback: TX lane 0 -> uo_out[0] -> (testbench wire) -> ui_in[0] -> RX lane 1
# ---------------------------------------------------------------------------
async def wire_uo0_to_ui0(dut):
    w = VectorWriter.get(dut.ui_in)
    pin = SignalBit(dut.uo_out, 0)
    v = pin.get()
    w.set_bit(0, v if v in ("0", "1") else "1")
    while True:
        v = await pin.wait_change()
        w.set_bit(0, v)


@cocotb.test()
async def test_uart_loopback(dut):
    """uart_tx (lane 0) and uart_rx (lane 1) in one image; uo_out[0] is wired
    to ui_in[0] in the testbench (cocotb copies the bit on every change). The
    line is also checked with UartSink."""
    rng = random.Random(SEED + 4)
    for baud, n in ((115200, 10), (1_000_000, 24)):
        host = await bringup(dut, ui_idle={0: 1})
        src = read_program("uart_tx") + "\n" + read_program("uart_rx")
        img = assemble("uart_loop", {"BAUD": baud}, source=src)
        assert img["enable_mask"] == 0b11
        sink = UartSink(SignalBit(dut.uo_out, 0), baud).start()
        await host.load(img)
        # Wire the loop only once the TX lane drives the idle level: before
        # the lane runs, uo_out[0] is 0 (reset value, spec 1.1), which the RX
        # lane would take as a start bit (see report).
        await wait_ns(1000)
        assert str(dut.uo_out.value[0]) == "1", "TX line not idle high after load"
        wire = cocotb.start_soon(wire_uo0_to_ui0(dut))
        data = [rng.randrange(256) for _ in range(n)]
        data[0], data[1] = 0x00, 0xFF
        got = []
        sent = 0
        # host: keep TX fed and RX drained; one word in each direction per frame
        k = min(4, n)
        await host.txf_write(TX_LANE, data[:k])
        sent = k
        t_limit = now_ns() + (n + 4) * frame_ns(baud) * 1.2 + 200_000
        while len(got) < n:
            assert now_ns() < t_limit, f"{baud} Bd: loopback timeout, got {len(got)}/{n}"
            fstat = await host.read1(0x02)
            if host.rx_not_empty(fstat, RX_LANE):
                got += rx_bytes(await host.rxf_read(RX_LANE, 1))
            if sent < n and not host.tx_full(fstat, TX_LANE):
                await host.txf_write(TX_LANE, data[sent])
                sent += 1
        assert got == data, f"{baud} Bd loopback: sent {[hex(b) for b in data]} got {[hex(b) for b in got]}"
        await wait_ns(2 * frame_ns(baud))
        frames = list(sink.frames)
        assert [f.data for f in frames] == data and not sink.error_frames(), \
            f"{baud} Bd: line check {[(f.data, f.errors) for f in frames]}"
        assert await host.rx_empty(RX_LANE)
        await host.check_flags_clean(f"{baud} Bd loopback: ")
        dut._log.info(f"loopback {baud} Bd: {n} bytes ok, line baud error {sink.baud_error_pct():+.4f} %")
        sink.stop()
        wire.cancel()


# ---------------------------------------------------------------------------
# Baud sweep
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_uart_sweep_tx(dut):
    """uart_tx across the baud sweep: data, framing, measured baud error
    (least squares over all edges) within max_div_dev_pct of the CLKDIV
    prediction and <= 2 %, every edge within MAX_EDGE_DEV_PCT of a bit of its
    ideal position (divider jitter of the fractional CLKDIV)."""
    rng = random.Random(SEED + 6)
    rows = []
    for baud, n in sweep_rates():
        dut._log.info(f"TX sweep: {baud} Bd, {n} bytes")
        sw = Stopwatch()
        await clk_align(dut, not rows)
        host = await bringup(dut)
        img = assemble("uart_tx", {"BAUD": baud})
        clkdiv = lane_clkdiv(img, TX_LANE)
        sink = UartSink(SignalBit(dut.uo_out, 0), baud).start()
        await host.load(img)
        data = [rng.randrange(256) for _ in range(n)]
        data[0], data[1] = 0x55, 0x00
        try:
            frames = await feed_tx(host, TX_LANE, data, sink, timeout_ns=int(3 * frame_ns(baud) + 100_000))
        except SimTimeoutError:
            raise AssertionError(
                f"{baud} Bd: timeout; line frames {[(f.data, f.errors) for f in sink.frames]}, "
                f"{sink.glitches} glitches, sent {[hex(b) for b in data]}") from None
        err, _ = check_tx_frames(sink, frames, data, baud, clkdiv)
        pred = divider_error_pct(baud, clkdiv)
        dev = edge_deviation_pct(frames, baud)
        sink.stop()
        await host.check_flags_clean(f"{baud} Bd: ")
        assert abs(err - pred) <= max_div_dev_pct(baud), \
            f"{baud} Bd: measured baud error {err:+.4f} % vs divider prediction {pred:+.4f} %"
        assert dev <= MAX_EDGE_DEV_PCT, f"{baud} Bd: an edge is {dev:.2f} % of a bit off its ideal position"
        rows.append(f"TX {baud:>8} Bd  CLKDIV {clkdiv:9.5f}  divider {pred:+.4f} %  measured {err:+.4f} %  "
                    f"max edge dev {dev:5.2f} % of a bit  ({n} bytes, {sw.us():.0f} us sim)")
    dut._log.info("UART TX baud sweep:\n" + "\n".join(rows))


@cocotb.test()
async def test_uart_sweep_rx(dut):
    """uart_rx across the baud sweep: back-to-back random bytes at the nominal
    rate, and (rates >= 115200) with the source RX_SKEW_PCT slow and fast."""
    rng = random.Random(SEED + 7)
    rows = []
    first = True
    for baud, n in sweep_rates():
        sw = Stopwatch()
        skews = (0.0, -RX_SKEW_PCT, RX_SKEW_PCT) if baud >= 115200 else (0.0,)
        for skew in skews:
            dut._log.info(f"RX sweep: {baud} Bd, source {skew:+} %")
            await clk_align(dut, first)
            first = False
            host, img = await load_rx(dut, baud)
            src = UartSource(PortBit(dut.ui_in, 0), baud, baud_error_pct=skew)
            data = [rng.randrange(256) for _ in range(n)]
            data[0], data[1] = 0x55, 0xAA
            words = await rx_stream(host, RX_LANE, src, [(b, False) for b in data], baud)
            assert rx_bytes(words) == data, (f"{baud} Bd {skew:+} %: sent {[hex(b) for b in data]} "
                                             f"got {[hex(w) for w in words]}")
            assert await host.rx_empty(RX_LANE), f"{baud} Bd {skew:+} %: extra words"
            await host.check_flags_clean(f"{baud} Bd {skew:+} %: ")
        clkdiv = lane_clkdiv(img, RX_LANE)
        rows.append(f"RX {baud:>8} Bd  CLKDIV {clkdiv:9.5f}  divider {divider_error_pct(baud, clkdiv):+.4f} %  "
                    f"source skews {', '.join(f'{k:+.0f} %' for k in skews)} ok  ({n} bytes each, "
                    f"{sw.us():.0f} us sim)")
    dut._log.info("UART RX baud sweep:\n" + "\n".join(rows))
