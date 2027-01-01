# Vernier — Program catalogue

Every program in `programs/`, what it does, what it uses, how the host talks to
it, how fast it runs and which test checks it. Syntax and instruction
semantics: `docs/isa.md`. Normative behaviour: `docs/spec.md`.

- **Word counts** are the number of IMEM words emitted by
  `python tools/vasm.py programs/<name>.vasm --listing`.
- **Defaults** (lane, pins, rates) are the `.define` values in each file. Change
  them with `-D NAME=VALUE` or in a copy of the file.
- **Measured values** come from the RTL regression of 2027-01-01
  (106 of 106 cocotb tests passed) unless marked otherwise. All simulations use
  `clk` = 50 MHz.

---

## Programs written after the RTL freeze

Five programs were written after the last change to `src/` (commit `ed748ca`,
2027-01-01 04:16; the last RTL change is `edf3167`, 2026-12-31 23:00). They run
on the frozen RTL without any hardware change. On a fabricated chip a new
protocol is added the same way: a new `.vasm` file.

| Program | Commit | Time (2027-01-01) |
|---------|--------|-------------------|
| `onewire_master` | `438d338` | 10:34 |
| `ws2812` | `08fb244` | 10:34 |
| `spi_target` | `ad392c2` | 10:34 |
| `tdc_pulse_measure` | `95fa9b6` | 10:34 |
| `spi_master_cpha1` | `58df39b` | 11:38 |

---

## Summary

| Program | Words | Lane | Pins (default) | FIFOs | TDC | Post-freeze | Main test |
|---------|-------|------|----------------|-------|-----|-------------|-----------|
| `uart_tx` | 4 | 0 | out P0 | TX | — | | `test/test_proto_uart.py` |
| `uart_rx` | 8 | 1 | in P0 | RX | — | | `test/test_proto_uart.py` |
| `spi_master` | 8 | 2 | out P1 SCK, P2 MOSI, P3 CS; in P9 MISO | TX, RX | — | | `test/test_proto_spi.py` |
| `spi_master_cpha1` | 8 | 2 | same as `spi_master` | TX, RX | — | yes | `test/test_proto_spi.py` |
| `i2c_master` | 9 | 3 | P8 SDA, P9 SCL (open drain) | TX, RX | — | | `test/test_proto_i2c.py` |
| `onewire_master` | 4 | 3 | P12 DQ (open drain) | TX, RX | — | yes | `test/test_proto_onewire.py` |
| `ws2812` | 4 | 2 | out P4 | TX | — | yes | `test/test_proto_ws2812.py` |
| `spi_target` | 10 | 0 | in P8 SCK, P9 MOSI, P10 CS_N; out P11 MISO | TX, RX | ch0 on CS_N | yes | `test/test_proto_spi_target.py` |
| `tdc_pulse_measure` | 10 | 1 | TDC input P13 | RX | ch1 | yes | `test/test_proto_tdc_measure.py` |
| `tdc_stream` | 5 | 0 | TDC input P8 | RX | ch0 | | `test/test_tdc.py` (copy, see below) |

Pin numbers are lane pin indices: P0–P4 are `ui_in`/`uo_out[0..4]`, P8–P15
are `uio[0..7]` (see `docs/isa.md` §1.5). No program uses the event flags.

All ten programs together are 70 words; IMEM has 32.

Two combined images run in the regression:

| Image | Programs (lane) | Words | Test |
|-------|-----------------|-------|------|
| original four | `uart_tx` (0), `uart_rx` (1), `spi_master` (2), `i2c_master` (3, moved to P10/P11 with `SDA=10`) | 4 + 8 + 8 + 9 = 29 | `test/test_concurrency.py` |
| post-freeze four | `spi_target` (0), `tdc_pulse_measure` (1), `ws2812` (2), `onewire_master` (3) | 10 + 10 + 4 + 4 = 28 | `test/test_proto_postfreeze_concurrency.py` |

---

## Which programs fit together

An image is limited by:

- **IMEM**: the words of all programs in the image add up to at most 32. A
  program that runs on several lanes (several `.lane` lines) counts once.
- **Lanes**: 4. Each running program needs its own lane; with the default
  `LANE` values many pairs collide (for example `uart_tx` and `spi_target` both
  default to lane 0), so a combination may need `LANE` changed in a copy.
- **TDC channels**: `spi_target` and `tdc_stream` both use channel 0 (the
  channel number is written into their instructions, `tdcf0` / `wait 1 tdc 0`);
  `tdc_pulse_measure` uses channel 1.
- **Pins**: no output pin may have two owners (vasm checks this). vasm does not
  check inputs: with the defaults, `i2c_master` (P8/P9) collides with the MISO
  input of `spi_master` / `spi_master_cpha1` (P9) and with `spi_target`
  (P8–P11).
- **Host bandwidth**: one host SPI port (f_SCK ≤ 5 MHz) serves all lanes.

IMEM arithmetic, with the programs split into a small group (4–5 words:
`uart_tx`, `onewire_master`, `ws2812`, `tdc_stream`) and a large group
(8–10 words: `uart_rx`, `spi_master`, `spi_master_cpha1`, `i2c_master`,
`spi_target`, `tdc_pulse_measure`):

| Combination | Fits in 32 words? |
|-------------|-------------------|
| any 1–3 programs | yes (largest three: 10 + 10 + 9 = 29) |
| 4 programs, at most 2 from the large group | yes (at most 10 + 10 + 5 + 4 = 29) |
| 4 programs, 3 large + 1 small | yes (28–32 words), **except** `i2c_master` + `spi_target` + `tdc_pulse_measure` + any small program (33) |
| 4 programs from the large group | no (at least 8 + 8 + 8 + 9 = 33) |

Of the 4-program sets with distinct TDC channels, 164 fit and 18 do not.

---

## `uart_tx` — UART transmitter

- **Purpose**: 8N1 asynchronous serial output, LSB first.
- **Words**: 4. **Lane** 0. **Pin**: TX = P0 (`uo_out[0]`).
- **Host words**: one TX word per byte, byte in [7:0] (bits [15:8] ignored).
- **Algorithm**: 8 lane ticks per bit, `clkdiv = SYSCLK/(BAUD*8)`. `pull block`
  with side-set 1 is the stop bit (8 ticks) and holds the line high while the
  FIFO is empty; `.init nop side 1` sets the idle level at load time.
- **Rates**: tested from 9600 to 3.125 Mbaud. CLKDIV ≥ 1 would allow up to
  6.25 Mbaud; rates above 3.125 Mbaud were not tested.
- **Tests**: `test_proto_uart.py` (`test_uart_tx_bauds` at 9600, 115200 and
  1 Mbaud; `test_uart_sweep_tx`; `test_uart_loopback` with `uart_rx`),
  `test_concurrency.py`, gate-level `test_gl.py` (1 Mbaud),
  `test_host_board.py` (loaded through the demo-board SPI engine).

Baud error (full sweep, `UART_SWEEP=full`). "Divider" is the error predicted
from CLKDIV rounding; "measured" is a least-squares fit over all edges on the
pin by the `UartSink` model; "max edge dev" is the largest distance of an
edge from its ideal position, caused by the one-`clk` jitter of a fractional
divider.

| Baud | CLKDIV | Divider | Measured | Max edge dev |
|------|--------|---------|----------|--------------|
| 9600 | 651.04297 | −0.0002 % | −0.0001 % | 0.01 % of a bit |
| 19200 | 325.51953 | +0.0004 % | +0.0014 % | 0.03 % |
| 57600 | 108.50781 | −0.0008 % | +0.0013 % | 0.11 % |
| 115200 | 54.25391 | −0.0008 % | −0.0021 % | 0.19 % |
| 230400 | 27.12500 | +0.0064 % | +0.0064 % | 0.06 % |
| 460800 | 13.56250 | +0.0064 % | −0.0304 % | 0.45 % |
| 921600 | 6.78125 | +0.0064 % | +0.0209 % (+0.0351 % in the CI sweep) | 1.43 % |
| 1000000 | 6.25000 | 0 | 0 (exact) | 0 |
| 1500000 | 4.16797 | −0.0312 % | −0.1002 % (−0.0968 % in the CI sweep) | 3.00 % |
| 2000000 | 3.12500 | 0 | 0 (exact) | 0 |
| 3125000 | 2.00000 | 0 | 0 (exact) | 0 |

## `uart_rx` — UART receiver

- **Purpose**: 8N1 asynchronous serial input, LSB first; frames with a bad
  stop bit are discarded.
- **Words**: 8. **Lane** 1. **Pin**: RX = P0 (`ui_in[0]`).
- **Host words**: one RX word per byte, byte in [15:8], [7:0] = 0.
- **Algorithm**: `wait 0 pin 0` finds the start bit, a delay of 11 ticks (at 8
  ticks per bit) moves to the middle of bit 0, then 8 samples 8 ticks apart.
  `jmp pin` checks the stop bit. A frame takes 77 ticks (< 80), so a
  transmitter up to about 3.8 % fast does not accumulate start-detection lag
  (program comment).
- **Rates and tolerance**: tested from 9600 to 3.125 Mbaud. At every rate
  ≥ 115200 the sweep also receives from a source 2 % slow and 2 % fast;
  `test_uart_rx_baud_tolerance` (back-to-back) and
  `test_uart_rx_baud_tolerance_gapped` receive from a source 3 % slow and 3 %
  fast at 115200 and 1 Mbaud.
- **Limits**: `push block` stalls when the RX FIFO is full. The host must read
  before the 5th unread byte completes, or the lane stops receiving
  (`test_uart_rx_fifo_full_then_drain` fills all 4 entries and reads them back).
- **Tests**: `test_proto_uart.py` (`test_uart_rx_bauds`, the tolerance tests,
  `test_uart_rx_framing_error`, `test_uart_rx_fifo_full_then_drain`,
  `test_uart_sweep_rx`, `test_uart_loopback`), `test_concurrency.py`.

## `spi_master` — SPI controller, CPHA = 0 (modes 0 and 2)

- **Purpose**: SPI controller, 8-bit frames, MSB first, CS asserted per byte.
- **Words**: 8. **Lane** 2. **Pins**: SCK = P1, MOSI = P2, CS = P3
  (`uo_out[1..3]`), MISO = P9 (`uio_in[1]`).
- **Host words**: TX word = byte << 8; RX word = received byte in [7:0].
- **Algorithm**: SCK is the side-set, MOSI the OUT pin, CS the SET pin. One SCK
  period is 4 lane ticks. One byte, CS low to CS low with the FIFO kept full,
  takes 37 ticks (74 `clk` at CLKDIV 2, measured in the ISS).
- **Modes**: the file is mode 0 (CPOL 0). Mode 2 is not a `.define`:
  `test_proto_spi.py` builds it from this source by inverting every side-set
  value (`mode2_source()`).
- **Limits**: MISO passes the input synchroniser, so CLKDIV ≥ 2, which gives
  f_SCK ≤ 6.25 MHz.
- **Tested**: mode 0 at CLKDIV 2, 4, 10 (6.25, 3.125, 1.25 MHz); mode 2 at
  CLKDIV 4 (3.125 MHz), against the `SpiTarget` model (MOSI setup/hold 40 ns,
  CS lead/lag 40 ns). `test_spi_phase_mismatch_detected` checks that the model
  catches a mode mismatch. `test_concurrency.py` runs it at CLKDIV 4.

## `spi_master_cpha1` — SPI controller, CPHA = 1 (modes 1 and 3) — post-freeze

- **Purpose**: same interface, pins and timing as `spi_master`; data changes
  on the leading SCK edge and is sampled on the trailing edge.
- **Words**: 8. **Lane** 2. **Pins**: as `spi_master`.
- **Host words**: TX byte << 8; RX byte in [7:0].
- **Modes**: `-D CPOL=0` (mode 1, default) or `-D CPOL=1` (mode 3).
- **Limits**: CLKDIV ≥ 2 (MISO is sampled 2 ticks after the target changes it),
  f_SCK ≤ 6.25 MHz.
- **Tested**: mode 1 at CLKDIV 2, 4, 10; mode 3 at CLKDIV 2 and 4
  (`test_spi_mode1`, `test_spi_mode3`): 6.25 MHz SCK at CLKDIV 2 in both modes.

## `i2c_master` — I2C controller

- **Purpose**: I2C controller with open-drain outputs and clock stretching.
- **Words**: 9. **Lane** 3. **Pins**: SDA = P8 (`uio[0]`), SCL = P9 (`uio[1]`);
  external pull-ups. Lines are pulled low with `pin_dir = 1` and released with
  `pin_dir = 0`; `pin_out` stays 0.
- **Host words** (TX, one per command; autopull at 13 bits):

  | Command | TX word | RX word |
  |---------|---------|---------|
  | START / repeated START | `0x0008` | none |
  | STOP | `0x0010` | none |
  | WRITE byte *b* | `0x8000 \| (~b & 0xFF) << 4` | [8:1] byte seen on SDA (echo), [0] ACK bit (0 = ACK) |
  | READ, then ACK | `0x8008` | [8:1] byte read, [0] = 0 |
  | READ, then NACK | `0x8000` | [8:1] byte read, [0] = 1 |

  A byte command pushes one RX word after 9 SCL clocks (autopush at 9 bits).
- **Timing**: one tick = 1/(16·FSCL), 16 ticks per bit, SCL low 8 ticks. The
  SCL-high times (tHIGH, tSU;STA, tSU;STO) are counted from the tick at which
  SCL is seen high, so they hold when a target stretches the clock.
- **Rates**: default FSCL = 95 kHz (5 % below the standard-mode limit; 100 kHz
  also passes the model, per the program header). Fast mode: at 375 kHz all
  UM10204 fast-mode limits are met (min tLOW 1320 ns ≥ 1300, min tHIGH 1320 ns,
  max f_SCL 375.9 kHz). At exactly 400 kHz the data is still correct but
  tLOW = 1240 ns < 1300 ns (60 ns, 4.6 % short) and is the only violation.
  This is a limit of the symmetric 9-instruction program (tLOW = 8 ticks =
  half a bit); the highest compliant rate is about 384 kHz.
- **Tests**: `test_proto_i2c.py` against the `I2cTarget` model (UM10204
  timing) on the pull-up bus of `test/tb.v`: `test_i2c_write_then_read`,
  `test_i2c_nack`, `test_i2c_clock_stretching`, `test_i2c_random_registers`,
  `test_i2c_fast_mode` (375 kHz), `test_i2c_400k_tlow_limit`.
  `test_concurrency.py` runs it on P10/P11.

## `onewire_master` — 1-Wire master, standard speed — post-freeze

- **Purpose**: 1-Wire bus master (reset/presence, read and write slots).
- **Words**: 4. **Lane** 3. **Pin**: DQ = P12 (`uio[4]`), open drain, external
  pull-up.
- **Algorithm**: a time-slot sequencer. One tick = 2 µs (CLKDIV 100); each
  slot is 34 ticks = 68 µs and is described by 3 bits from the TX FIFO: p0 =
  DQ at 0 µs, p1 = DQ at 6 µs, DQ sampled at 10 µs, p2 = DQ from 62 to 68 µs
  (1 = pull low).

  | Slot | (p0, p1, p2) |
  |------|--------------|
  | write 1 / read | (1, 0, 0) |
  | write 0 | (1, 1, 0) |
  | idle | (0, 0, 0) |
  | reset low | (1, 1, 1) |

  Reset and presence: 8 × (1,1,1), then (1,0,0) releases DQ 550 µs after it
  fell; the next (0,0,0) samples the presence pulse 72 µs after the release;
  then at least 7 more idle slots.
- **Host words**: TX: 5 slots per word, slot *k* in bits [3k+2:3k] (p0 = bit
  3k), bit 15 ignored, pad with idle slots. RX: one word per TX word, the 5
  samples in [15:11] (slot 0 in bit 11).
- **Rate**: 68 µs per bit, 14.7 kbit/s, 544 µs per byte.
- **Limits**: the host must read the RX FIFO within 4 words (1.36 ms),
  otherwise the 5th sample stalls inside a slot.
- **Tests**: `test_proto_onewire.py` against a `OneWireSlave` model with
  DS18B20 datasheet timing: reset/presence with three presence timings and
  with no device, READ ROM (CRC checked), scratchpad read, MATCH ROM.
  `test/iss_tests/test_programs_postfreeze.py` checks slot timing and sample
  points to the `clk` in the ISS.

## `ws2812` — WS2812B LED chain driver — post-freeze

- **Purpose**: one-wire NRZ output for WS2812B LEDs (24-bit GRB per LED, MSB
  first). Step-by-step construction: `docs/isa.md` §5.
- **Words**: 4. **Lane** 2. **Pin**: DOUT = P4 (`uo_out[4]`), push-pull, idles
  low.
- **Host words**: 12 bits per TX word in [15:4] (autopull at 12); one LED = 2
  words: `(G << 4 | R >> 4) << 4`, then `((R & 15) << 8 | B) << 4`. A frame
  ends when the host stops writing; the lane then stalls with DOUT low, and the
  host waits ≥ RES before the next frame.
- **Timing**: tick 40 ns (CLKDIV 2). Default (WS2812B): T0H 400 ns, T1H 800 ns,
  T0L 840 ns, T1L 440 ns; 1.24 µs per bit (806 kbit/s), 29.8 µs per LED.
  WS2812B-V5 with `-D T1=8 -D T2=8 -D T3=16`: 320 / 640 / 960 / 640 ns,
  1.28 µs per bit.
- **Limits**: the TX FIFO holds 2 LEDs (about 60 µs of data) and the lane
  takes a word every 14.9 µs, so the host must refill it at that rate while a
  frame is sent; an underrun stretches a low phase.
- **Tests**: `test_proto_ws2812.py` with the `Ws2812Chain` model (WS2812B and
  V5 datasheet windows): three frames of 8, 5 and 12 random LEDs per timing,
  and a 20 µs pause inside a frame that the model must report. Measured:
  T0H 400 ns, T1H 800 ns, lows 440–840 ns (WS2812B); T0H 320 ns, T1H 640 ns,
  lows 640–960 ns (V5). The ISS test checks every pulse to the `clk`.

## `spi_target` — SPI target (peripheral), mode 0 — post-freeze

- **Purpose**: SPI target, 8-bit words, MSB first, full duplex, with abort on
  CS_N at any bit. The TDC technique is explained in `docs/isa.md` §6.
- **Words**: 10. **Lane** 0. **Pins**: SCK = P8, MOSI = P9, CS_N = P10 (inputs,
  `uio[0..2]`), MISO = P11 (`uio[3]`), driven only while CS_N is low.
- **TDC**: channel 0 on CS_N (SRC 10), rising edges only, owner = the lane.
- **Host words**: TX: one word per MISO byte, byte << 8, queued one frame at a
  time (a word queued for the next frame before CS_N rises is dropped). An
  empty TX FIFO sends 0x00. RX: one word per complete MOSI byte, byte in [7:0];
  after an aborted byte, [15:8] holds the partial bits, so the host masks
  [7:0]. A full RX FIFO drops bytes; the lane never stalls on the host.
- **Timing** (CLKDIV 1): MISO valid ≤ 140 ns after SCK falls at a byte
  boundary (≤ 100 ns inside a byte) and ≤ 100 ns after CS_N falls; SCK high
  must last ≥ 80 ns; MOSI hold ≥ 80 ns; CS_N high time + lead ≥ 200 ns.
- **Rate**: maximum f_SCK about 3.3 MHz (SCK low ≥ 140 ns + the controller's
  MISO setup, at 10 ns setup). Tested at 2.5 and 3.125 MHz (MISO changes
  80–140 ns after SCK/CS_N falls); at 4.17 MHz it fails, and
  `test_spi_target_too_fast` asserts the failure.
- **Tests**: `test_proto_spi_target.py` against the `SpiController` model:
  full duplex at both rates, CS_N abort after 1, 3 and 7 bits of a byte, TX
  underrun and RX overflow, the 4.17 MHz failure. ISS tests in
  `test/iss_tests/test_programs_postfreeze.py`.

## `tdc_pulse_measure` — pulse width with sub-clock resolution — post-freeze

- **Purpose**: measure the width of each high pulse on an input with the TDC.
- **Words**: 10. **Lane** 1. **Input**: P13 (`uio[5]`, TDC SRC 13; any TDC
  source works).
- **TDC**: channel 1, rising and falling edges, glitch events off, W = 383,
  owner = the lane. `.init mov y, tdcf1` pops an event left pending from
  earlier use (for example a calibration run).
- **Host words**: three RX words per pulse: w0 = fine word of the rising
  edge; w1 = ΔC = coarse_fall − coarse_rise (mod 2^16, clock periods);
  w2 = fine word of the falling edge. The host computes
  `width = ΔC·T − LUT[fine_fall] + LUT[fine_rise]`, with the LUT from
  `tools/calib` (`docs/tdc.md` §3). The `pol` bits show whether the pairing
  is out of step (input high at start); the host then RESTARTs the lane.
- **Limits**: high time ≥ L + 3 clk and low time ≥ L + 5 clk (L = 3, spec
  §6.2); pulses shorter than 65536 clk (1.31 ms). Each push blocks on a full
  RX FIFO; a pulse arriving meanwhile is dropped (`FLAGS.TDC1_OVR`).
- **Accuracy in simulation** (behavioural delay cells, τ calibrated from a
  clk/2 snapshot): 40 pulses from 258.9 ns to 19.94 µs at random ps phases:
  error −55.4 to +69.8 ps, **rms 33.0 ps** (uniform taps, τ = 82.14 ps). With
  `+vn_dnl` (every tap 70–130 % of nominal) and a nominal LUT instead of a
  code-density LUT: rms 88.8 ps. In the post-freeze concurrency test (53
  pulses while three other lanes run): rms 35.8 ps.
- **Tests**: `test_proto_tdc_measure.py` (calibrate, load, measure; the
  expected width is the stimulus itself), `test_proto_postfreeze_concurrency.py`,
  ISS word-format test.

## `tdc_stream` — stream TDC timestamps

- **Purpose**: send every edge timestamp of TDC channel 0 to the host.
- **Words**: 5. **Lane** 0. **Input**: P8 (`uio_in[0]`, SRC 8).
- **TDC**: channel 0, rising and falling edges, glitch events on (vasm
  default), `WINDOW` = 243 (taps per clock period of the simulation model;
  set it from calibration).
- **Host words**: two RX words per edge: coarse (TB), then the fine word
  {valid, pol, glitch, nofine, 000, fine[8:0]}. Convert with `tools/calib`.
- **Limits**: both pushes block on a full RX FIFO (2 edges); edges that arrive
  while the lane is blocked and an event is pending are dropped
  (`FLAGS.TDC0_OVR`).
- **Tests**: `test/test_tdc.py::test_tdc_stream_program` loads
  `programs/tdc_stream.vasm` itself (channel 0 on `uio_in[0]`, lane 0) and checks
  10 edges against the model. `test/test_tdc.py::test_wait_tdc_stream` runs an
  inline copy of the same 5 instructions on lane 2 with channel 1 (SRC 13,
  `glitch=0`) and checks 20 edges: FIFO words equal `LAST_C`/`LAST_F` and the
  model, no overrun, lane stalled on `wait` between events.
