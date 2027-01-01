# SPDX-License-Identifier: Apache-2.0
"""End-to-end WS2812B tests: programs/ws2812.vasm (lane 2, DOUT = P4 =
uo_out[4]) against the independent Ws2812Chain model (test/models/ws2812.py,
Worldsemi WS2812B and WS2812B-V5 datasheet timing).

Host words (from the header of programs/ws2812.vasm): 2 TX words per LED,
12 bits each in [15:4]: (G << 4 | R >> 4) << 4, ((R & 15) << 8 | B) << 4.
A frame ends when the host stops writing; the host waits >= RES to latch.

Run: cd test && make COCOTB_TEST_MODULES=test_proto_ws2812 SIM_BUILD=sim_build/ws
"""

from __future__ import annotations

import random

import cocotb

from models.pins import SignalBit
from models.ws2812 import Ws2812Chain, Ws2812Timing
from proto_common import EdgeRecorder, assemble, bringup, now_ns, wait_ns

LANE = 2
DOUT = 4
V5 = {"T1": 8, "T2": 8, "T3": 16}


def led_words(pixels):
    out = []
    for g, r, b in pixels:
        out += [((g << 4) | (r >> 4)) << 4, (((r & 15) << 8) | b) << 4]
    return out


async def ws_send(host, pixels, timeout_ns=None):
    """Keep the TX FIFO topped up (one word whenever it is not full) until all
    words are written. One FSTAT read + one 1-word write takes ~13 us over
    the 5 MHz host port; the lane needs a word every 12 bits (~15 us)."""
    words = led_words(pixels)
    t_limit = now_ns() + (timeout_ns or 40_000 * len(pixels) + 100_000)
    sent = 0
    while sent < len(words):
        assert now_ns() < t_limit, f"WS2812 feed timeout at word {sent}/{len(words)}"
        fstat = await host.read1(0x02)
        if not host.tx_full(fstat, LANE):
            await host.txf_write(LANE, [words[sent]])
            sent += 1
    # until the lane has taken the last word (the FIFO is empty)
    while not host.tx_empty(await host.read1(0x02), LANE):
        pass


async def ws_setup(dut, timing, defines=None, n_leds=12):
    host = await bringup(dut)
    chain = Ws2812Chain(SignalBit(dut.uo_out, DOUT), n_leds=n_leds, timing=timing).start()
    rec = EdgeRecorder(SignalBit(dut.uo_out, DOUT))
    await host.load(assemble("ws2812", defines))
    return host, chain, rec


def gaps(rec, min_ns):
    """Low times >= min_ns (from falls to the next rise)."""
    out = []
    for f in rec.fall:
        nxt = [r for r in rec.rise if r > f]
        if nxt and nxt[0] - f >= min_ns:
            out.append(nxt[0] - f)
    return out


async def run_frames(dut, timing, defines, tag):
    rng = random.Random(hash(tag) & 0xFFFF)
    host, chain, rec = await ws_setup(dut, timing, defines)
    # the lane still shifts up to 12 bits (~15 us) after the FIFO is empty
    res_wait = timing.res_min + 30_000
    frames = []
    for n in (8, 5, 12):
        px = [(rng.randrange(256), rng.randrange(256), rng.randrange(256)) for _ in range(n)]
        await ws_send(host, px)
        await wait_ns(res_wait)
        frames.append(px)
        assert len(chain.frames) == len(frames), f"{tag}: {len(chain.frames)} latches after {len(frames)} frames"
        assert chain.frames[-1] == px, f"{tag}: frame {len(frames)} latched {chain.frames[-1]} != {px}"
    # LEDs beyond a short frame keep their colour
    leds = list(frames[2])
    assert chain.leds == leds, f"{tag}: LED colours {chain.leds}"
    chain.stop()
    rec.stop()
    assert not chain.errors, f"{tag}: Ws2812Chain errors:\n  " + "\n  ".join(chain.errors[:20])
    await host.check_flags_clean(f"{tag}: ")
    # latch gaps: exactly one low >= RES per frame (the gap after it), none inside
    long_lows = gaps(rec, timing.res_min)
    assert len(long_lows) == 2, f"{tag}: low gaps >= RES between frames: {long_lows}"
    hi, lo = chain.highs_ns, chain.lows_ns
    h0 = [h for h in hi if h < 600]
    h1 = [h for h in hi if h >= 600]
    dut._log.info(f"{tag}: {sum(len(f) for f in frames)} LEDs in 3 frames ok; "
                  f"T0H {min(h0):.0f}..{max(h0):.0f} ns, T1H {min(h1):.0f}..{max(h1):.0f} ns, "
                  f"low {min(lo):.0f}..{max(lo):.0f} ns; latch gaps "
                  f"{', '.join(f'{g / 1000:.1f}' for g in long_lows)} us")


@cocotb.test()
async def test_ws2812b_frames(dut):
    """Three frames (8, 5, 12 LEDs, random GRB) with the default timing,
    checked against the WS2812B datasheet windows; latch only in the gaps."""
    await run_frames(dut, Ws2812Timing.ws2812b(), None, "WS2812B")


@cocotb.test()
async def test_ws2812b_v5_frames(dut):
    """Same with the WS2812B-V5 timing (-D T1=8 T2=8 T3=16, RES >= 280 us)."""
    await run_frames(dut, Ws2812Timing.ws2812b_v5(), V5, "WS2812B-V5")


@cocotb.test()
async def test_ws2812_short_gap_no_latch(dut):
    """A pause shorter than RES inside a frame is not a latch but a timing
    error the model reports (the host must keep the FIFO fed)."""
    rng = random.Random(5)
    t = Ws2812Timing.ws2812b()
    host, chain, rec = await ws_setup(dut, t)
    px = [(rng.randrange(256), rng.randrange(256), rng.randrange(256)) for _ in range(4)]
    await ws_send(host, px[:2])
    await wait_ns(20_000)              # underrun: 20 us low, < RES
    await ws_send(host, px[2:])
    await wait_ns(t.res_min + 30_000)
    chain.stop()
    rec.stop()
    assert len(chain.frames) == 1 and chain.frames[0] == px, chain.frames
    # one bad low time (and its bit period), both at the end of the pause
    assert any("L = " in e for e in chain.errors), chain.errors
    assert len({e.split(":")[0] for e in chain.errors}) == 1, chain.errors
    dut._log.info(f"short gap reported: {chain.errors}")
