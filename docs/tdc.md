# Vernier — Time-to-digital converter

Vernier timestamps input edges with a resolution well below its 20 ns clock
period. Two TDC channels each sample a 384-tap delay line on every clock edge.
The lanes read the timestamps like any other data source, so a program can
measure pulse widths, phase differences or jitter and stream the results to the
host. This document covers the circuit, the event logic, calibration, the
post-layout delay numbers and the measured accuracy in simulation.

Normative behaviour is in `docs/spec.md` §6. RTL: `src/vn_tdc.v`, hand cells in
`src/vn_cells.v`. Host-side calibration: `tools/calib/`.

---

## 1. Circuit

```mermaid
flowchart LR
    SRC["SRC mux<br/>ui_in[0..4], uio_in[0..7],<br/>clk/2, ring osc., 0"] --> EN["EN gate"]
    EN --> T0["tap 0"] --> T1["tap 1"] --> TD["…"] --> T383["tap 383"]
    T0 & T1 & T383 --> S1["stage-1 flops<br/>(384, clk)"]
    S1 --> S2["stage-2 flops<br/>(hold on FREEZE)"]
    S2 --> MAJ["3-tap majority<br/>bubble filter"]
    MAJ --> ENC["first tap ≠ tap 0<br/>12 groups × 32, 2 cycles"]
    ENC --> EVT["event logic<br/>edge / glitch / nofine"]
    EVT --> PEND["pending register<br/>(coarse, fine word)"]
    PEND --> LANE["lanes: WAIT tdc,<br/>MOV TDCCc / TDCFc"]
    S2 --> SNAP["host: TDC_SNAPSHOT<br/>(48 bytes)"]
```

- **Delay line.** 384 hand-instantiated `sg13cmos5l_buf_1` cells per channel.
  Each cell is marked dont-touch (`RSZ_DONT_TOUCH_RX` in `src/config.json`), so the
  resizer cannot resize it or insert buffers. The SDC declares false paths through
  the cells (`src/vernier.sdc`), because the input is asynchronous and the line is
  deliberately longer than one clock period at typical conditions.
- **Sampling.** Stage-1 flops capture every tap at each clock edge. An input edge
  that arrived Δ before the clock edge has reached the taps whose cumulative delay
  is at most Δ. Stage-2 flops give a second cycle to resolve metastability, and
  they hold their value while `FREEZE` is set, so the host can read a raw snapshot
  of all 384 taps.
- **Bubble filter.** `m[i] = maj(s2[i−1], s2[i], s2[i+1])` removes single-tap
  bubbles caused by unequal flop clock arrival and metastability. The end taps are
  passed through unchanged.
- **Encoder.** It finds the first tap `k` in `[1, W]` whose filtered value differs
  from tap 0, where `W` is the programmable window. The search is split into 12
  groups of 32 taps and pipelined over two cycles, to keep the 384-input priority
  encoder off the critical path.

## 2. Events

An event is evaluated every clock cycle. It compares `m[0]` with `m[0]` of the
previous cycle, which tells whether an edge has entered the line, and it uses the
first differing tap `k`:

| Condition | Event | Fine word flags |
|-----------|-------|-----------------|
| `m[0]` changed and `k` found | edge, `fine = k`, `pol = m[0]` | — |
| `m[0]` changed, no `k` in the window | edge, `fine = 0` | `nofine` |
| `m[0]` unchanged, `k` found, `GLITCH_EN` | glitch, `fine = k`, `pol = m[k]` | `glitch` |

- **Filters and blanking.** Rising and falling edges are enabled separately
  (`RISE_EN`, `FALL_EN`). For 7 cycles after `EN` rises no events are reported,
  because the gated line is still settling. Without this, enabling a channel on a
  high input would report a false edge.
- **Timestamp.** The **coarse** part is the 16-bit timebase `TB` at the clock edge
  that captured the edge in stage 1; the RTL compensates the pipeline offset. The
  **fine** part counts the taps the edge travelled before that clock edge, so the
  edge time is

  ```
  t = coarse · T_clk − t(fine) + C
  ```

  where `t(fine)` comes from the calibration (§3) and `C` is a constant offset.
  Differences between two timestamps cancel `C`.
- **Pending register.** It holds one event. Only the channel's `OWNER` lane pops
  it (`MOV …, TDCFc`); any other lane can read the word without popping it. A new
  event that arrives while one is pending is dropped and sets `FLAGS.TDCn_OVR`.
- **Health counters.** `EVCOUNT`, `GLCOUNT`, `LAST_C` and `LAST_F` count or record
  every detected event, dropped ones included. They let the host check the input
  signal's quality (glitch rate, overruns) without a program.

## 3. Calibration

Tap delays vary with process, voltage and temperature (PVT) and from tap to tap,
so the host calibrates the line on the chip it runs on. Two on-chip sources
provide the data.

| Source (`SRC`) | What it gives | Tool |
|----------------|---------------|------|
| 5: clk/2 toggle | The line holds a transition at a fixed delay from the clock edge. Its position gives taps per clock period and tracks PVT drift. | `tools/calib/period.py` (`taps_per_period`) |
| 6: ring oscillator | Free-running and uncorrelated with `clk`, so edge arrival times are uniform over the period. The code histogram gives each tap's width: `width_k = T · count_k / N` (code-density method). | `tools/calib/density.py` (`DensityCalibration`) |

- **Ring oscillator.** 96 `dlygate4sd3_1` stages plus one NAND enable
  (`src/vn_fdly_ro.v`). Its only load is the TDC source mux.
- **Calibrated timestamps.** `DensityCalibration` turns a fine code into a time
  (a LUT of bin centres) and reports DNL and INL. The host then converts
  (coarse, fine) pairs with `time_ps()`.
- **Settings.** Calibrate with `W = 383` and `GLITCH_EN = 0`. In normal use, set
  `W` to the calibrated number of taps per period.

## 4. Post-layout delays

The tap delays below come from the signoff SDF of the final layout: OpenSTA after
parasitic extraction (RCX), LibreLane step `OpenROAD.STAPostPNR`. The extraction
tool is `tools/calib/sdf_taps.py`; per-tap data for all corners is in
`tools/calib/data/postpnr_taps.json`.

| Corner | τ rising (min..max) | τ falling (min..max) | 384-tap line | Taps per 20 ns (r/f) | Ring oscillator |
|--------|---------------------|----------------------|--------------|----------------------|-----------------|
| slow 1.08 V 125 °C | 119.8 ps (97..308) | 116.6 ps (97..278) | 46.1 ns | 174 / 178 | 113 ns (8.8 MHz) |
| typ 1.20 V 25 °C | 74.9 ps (60..194) | 72.7 ps (61..169) | 28.8 ns | 273 / 281 | 71 ns (14.1 MHz) |
| fast 1.32 V −40 °C | 49.5 ps (40..125) | 48.4 ps (40..112) | 19.0 ns | 384 / 384 | 48 ns (20.7 MHz) |

Values are for channel 0. Channel 1 is 3–4 % faster (typ 71.8 / 70.2 ps, 28.2 ns)
and more uniform (no tap more than 50 % wider than the mean, max DNL 0.5 LSB). The
FDLY line (same cell) measures 81.5 / 77.3 ps per tap at typical conditions,
31.3 ns in total.

What the numbers mean for users:

- **Rising and falling edges have different tap widths** (2–3 % apart). The line
  is non-inverting, so a rising input edge sees the rise delay of every cell and a
  falling edge the fall delay. Calibrate each polarity separately if you need the
  best accuracy; the fine word carries `pol`.
- **90 % of the taps are within −15 %..+28 % of the mean width.** On channel 0,
  6–9 taps, those with long wires between neighbouring cells, are more than 50 %
  wider, up to 2.6 times the mean, so the maximum DNL is about 1.6 LSB. Code-density calibration measures this; the nominal-τ formula
  does not.
- **The ring oscillator is not locked to `clk`**, so its edges walk across the
  clock period, which is what the code-density method needs. At the fast corner
  its frequency (20.7 MHz) is close to 2/5 of 50 MHz, so the phase walks slowly and
  a flat histogram needs more edges.
- **Known limitation at the fast corner.** At 1.32 V and −40 °C the 384-tap line
  covers 18.5–19.1 ns, less than the 20 ns clock period. An edge that arrives
  within the last ~1–1.5 ns before a sampling edge has already left the line and
  is reported with `nofine` set: about 5–8 % of random-phase edges at 50 MHz. With
  `clk` ≥ 55 MHz the line spans a full period at every corner. The RTL is frozen,
  so this is documented instead of fixed.

## 5. Accuracy in simulation

The behavioural cell model (`src/vn_cells.v`, `VERNIER_BEHAV`) gives each tap
82 ps. The `+vn_dnl` plusarg randomises every tap to 70–130 % of nominal. Results
of the regression (`test/test_tdc.py`, `test/test_proto_tdc_measure.py`):

| Test | Result |
|------|--------|
| `test_fine_accuracy` | fine code exact for 120/120 (ch0) and 40/40 (ch1) random-phase edges; time differences within 1 tap (max error 73 ps at τ = 82 ps) |
| `test_one_event_per_edge` | 1000 edges → 1000 events, 0 glitches, 2 `nofine` (edges in the last tap of the period) |
| `test_calib_density_sim` | 2026 ring-oscillator edges: per-tap width error rms 5.0 ps (max 16.7 ps), LUT error max 23.6 ps, DNL −0.04..+0.20 LSB |
| `test_clk2_period` | taps per period from the clk/2 snapshot 243.5 (true 243.9) |
| `test_bubble_filter` | injected single-tap bubbles do not move the fine code |
| `test_tdc_pulse_width` | 40 pulses of 259 ns to 19.9 µs at random ps phases, measured by a lane program: error −55..+70 ps, rms 33 ps |
| concurrency test (all four post-freeze programs) | 53 pulses while 1-Wire, WS2812 and SPI target run: rms 35.8 ps |

The pulse-width program (`programs/tdc_pulse_measure.vasm`, 10 instructions)
computes the coarse difference in the lane. The host then adds the fine
correction: `width = ΔC · T − t(fine_fall) + t(fine_rise)`. With `+vn_dnl` and a
nominal-τ LUT instead of a calibrated one, the rms error grows to 89 ps. That is
the reason for the code-density calibration in §3.

## 6. Example program

`programs/tdc_stream.vasm` streams every timestamp of channel 0 to the host:

```
.program tdc_stream
.wrap_target
    wait 1 tdc 0
    mov isr, tdcc0
    push block
    mov isr, tdcf0              ; pops the event
    push block
.wrap
.lane LANE
.tdc 0 src=SRC owner=LANE window=WINDOW en=1
```

`programs/spi_target.vasm` uses a TDC channel for something else: as an edge
detector on CS_N. A lane can wait on only one pin at a time. With the TDC
watching CS_N, the SPI target can react to CS_N rising at any bit while it waits
for SCK.
