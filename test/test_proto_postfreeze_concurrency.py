# SPDX-License-Identifier: Apache-2.0
"""The four post-freeze programs in one image, running at the same time:

    lane 0  spi_target         SCK/MOSI/CS_N/MISO = P8..P11 (uio[0..3]), TDC0 on CS_N
    lane 1  tdc_pulse_measure  input P13 (uio[5]), TDC1
    lane 2  ws2812             DOUT = P4 (uo_out[4])
    lane 3  onewire_master     DQ = P12 (uio[4]), open drain
    IMEM: 10 + 10 + 4 + 4 = 28 of 32 words; both TDC channels; all 4 lanes.

The .vasm files are concatenated and assembled as one source (each keeps its
own .define values). Every protocol keeps the checks of its own test module;
one host SPI port serves all four (Host's lock serialises transactions), so
WS2812 frames are limited to 2 LEDs (4 TX words, written in one transaction
into the empty FIFO: no refill needed while the frame is sent).

Run: cd test && make COCOTB_TEST_MODULES=test_proto_postfreeze_concurrency SIM_BUILD=sim_build/pf4
"""

from __future__ import annotations

import math
import random

import cocotb

from models.onewire import OneWireSlave, make_rom
from models.pins import SignalBit, UioBus, UioPushPull, now_ps
from models.spi_ctrl import SpiController
from models.ws2812 import Ws2812Chain
from proto_common import Stopwatch, assemble, bringup, read_program, wait_ns
from test_proto_onewire import (PIN as OW_PIN, PRESENCE_SLOT, RESET, OpenDrainMonitor, bytes_of,
                                crc8, ow_run, read_slots, write_slots)
from test_proto_spi_target import CS, MISO, MOSI, SCK, MisoEnableMonitor
from test_proto_tdc_measure import CH as TDC_CH, PIN as TDC_PIN, T_PS, calibrate_tau, pulse
from test_proto_ws2812 import DOUT, led_words

IMEM_DEPTH = 32
PROGS = ("spi_target", "tdc_pulse_measure", "ws2812", "onewire_master")
SPI_LANE, TDC_LANE, WS_LANE, OW_LANE = 0, 1, 2, 3


def combined_image():
    src = "\n".join(read_program(p) for p in PROGS)
    return assemble("postfreeze4", source=src)


@cocotb.test()
async def test_four_postfreeze_programs_concurrent(dut):
    rng = random.Random(0x4F4)
    sw = Stopwatch()
    host = await bringup(dut)
    bus = UioBus.get(dut)
    bus.release_all()
    tdc_in = UioPushPull(dut, TDC_PIN)
    tdc_in.set(0)
    spi = SpiController(dut, SCK, MOSI, CS, MISO, half_ns=200).start()
    await bus.clear_contention()

    tau, tpp, _ = await calibrate_tau(host)
    img = combined_image()
    n_words = len(img["imem"])
    dut._log.info(f"combined image: {n_words} IMEM words of {IMEM_DEPTH}, "
                  f"enable_mask=0x{img['enable_mask']:X}; tau {tau:.2f} ps")
    assert n_words <= IMEM_DEPTH and img["enable_mask"] == 0xF

    rom = make_rom(0x00C0_FFEE_0042)
    ow = OneWireSlave(dut, OW_PIN, rom=rom).start()
    odm = OpenDrainMonitor(dut, OW_PIN)
    oem = MisoEnableMonitor(dut, allowed=1 << OW_PIN)
    chain = Ws2812Chain(SignalBit(dut.uo_out, DOUT), n_leds=4).start()

    await host.load(img)
    await host.write_reg(0x03, 1 << (12 + TDC_CH))     # TDC1_OVR from the calibration
    await wait_ns(1000)

    res = {}
    done = {"ow": False}

    async def onewire_task():
        s = await ow_run(host, RESET + write_slots([0x33]) + read_slots(8))
        res["ow"] = s
        done["ow"] = True

    async def ws_task():
        frames = []
        while not done["ow"]:
            px = [(rng.randrange(256), rng.randrange(256), rng.randrange(256)) for _ in range(2)]
            while not host.tx_empty(await host.read1(0x02), WS_LANE):
                await wait_ns(5000)
            await host.txf_write(WS_LANE, led_words(px))
            frames.append(px)
            await wait_ns(2 * 30_000 + 60_000)          # 2 LEDs + RES + margin
        res["ws"] = frames

    async def spi_task():
        sent, got = [], []
        while not done["ow"]:
            n = rng.randrange(1, 5)
            tx = [rng.randrange(256) for _ in range(n)]
            mosi = [rng.randrange(256) for _ in range(n)]
            await host.txf_write(SPI_LANE, [b << 8 for b in tx])
            miso = await spi.transfer(mosi)
            await wait_ns(500)
            rx = await host.rxf_read(SPI_LANE, n)
            sent.append((tx, mosi))
            got.append((miso, rx))
            await wait_ns(rng.randrange(20_000, 80_000))
        res["spi"] = (sent, got)

    async def tdc_task():
        meas = []
        while not done["ow"]:
            w = rng.randint(250_000, 5_000_000)
            t0 = now_ps() + 100_000 + rng.randrange(T_PS)
            await pulse(tdc_in, t0, w)
            await wait_ns(600)
            words = await host.rxf_read(TDC_LANE, 3)
            meas.append((w, words))
            await wait_ns(rng.randrange(50_000, 150_000))
        res["tdc"] = meas

    tasks = [cocotb.start_soon(t()) for t in (onewire_task, ws_task, spi_task, tdc_task)]
    for t in tasks:
        await t
    await wait_ns(100_000)
    for m in (ow, odm, oem, chain, spi):
        m.stop()
    await wait_ns(100)

    # 1-Wire
    s = res["ow"]
    got_rom = bytes(bytes_of(s[len(RESET) + 8:]))
    assert s[PRESENCE_SLOT] == 0 and got_rom == rom and crc8(got_rom[:7]) == got_rom[7], got_rom.hex()
    assert not ow.errors, "OneWireSlave errors:\n  " + "\n  ".join(ow.errors[:20])
    assert not odm.errors, odm.errors[:5]
    # WS2812
    assert not chain.errors, "Ws2812Chain errors:\n  " + "\n  ".join(chain.errors[:20])
    assert chain.frames == res["ws"], (len(chain.frames), len(res["ws"]))
    # SPI target
    assert not spi.errors, "SpiController errors:\n  " + "\n  ".join(spi.errors[:20])
    assert not oem.errors, oem.errors[:5]
    for (tx, mosi), (miso, rx) in zip(*res["spi"]):
        assert miso == tx and rx == mosi, (tx, miso, mosi, rx)
    # TDC pulse widths
    from calib import decode_fine_word, nominal_lut
    lut = nominal_lut(tau)
    errs = []
    for w, words in res["tdc"]:
        fr, dc, ff = decode_fine_word(words[0]), words[1], decode_fine_word(words[2])
        assert fr["valid"] and fr["pol"] == 1 and ff["valid"] and ff["pol"] == 0, words
        errs.append(dc * T_PS - lut[ff["fine"]] + lut[fr["fine"]] - w)
    assert max(abs(e) for e in errs) <= 1.5 * tau, errs
    assert bus.contention_seen() == 0, f"uio contention 0x{bus.contention_seen():02X}"
    fstat = await host.read1(0x02)
    assert fstat & 0xF == 0, f"FSTAT=0x{fstat:04X}: RX FIFO not empty"
    await host.check_flags_clean()
    flags = await host.read1(0x03)
    assert not flags & 0x3000, f"TDC overrun: FLAGS=0x{flags:04X}"
    nspi = sum(len(tx) for tx, _ in res["spi"][0])
    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
    dut._log.info(f"all four concurrent ok: 1-Wire READ ROM {got_rom.hex()}; WS2812 "
                  f"{len(res['ws'])} frames x 2 LEDs; SPI target {nspi} bytes in "
                  f"{len(res['spi'][0])} frames; TDC {len(errs)} pulses, error "
                  f"{min(errs):+.1f}..{max(errs):+.1f} ps (rms {rms:.1f}); "
                  f"{host.n_xfers} host transactions, sim {sw.us():.0f} us")
