# Vernier — Execution Plan (v0, 2026-12-31)

Status: DRAFT. Owner: Gary Gao. This file is the single source of truth for scope,
schedule, and the "one GDS run" gate. The detailed contract (bit encodings, register
map) lives in `docs/spec.md` (to be written in Phase 1, derived from section 3 here).

---

## 1. Scope: the MUST list

| ID | Deliverable | Acceptance |
|----|-------------|------------|
| M1 | 4 PIO-style lanes sharing one instruction memory | ISA conformance suite passes vs. Python reference model (directed + random) |
| M2 | Host load port (SPI target) | All of IMEM + registers loadable and read back through the pins only; reload after reset works |
| M3 | UART / SPI / I2C as *programs* | Each protocol passes against an independent cocotb bus model, using programs built by the toolchain |
| M4 | TDC: sub-cycle edge timestamps + calibration | RTL with behavioral delay model: fine code monotonic, bubble-free, one event per edge; period + code-density calibration converges in host model |
| M5 | Toolchain | `vasm` assembler + `vernier` loader; same loader drives cocotb and (later) the RP2350 |
| M6 | GDS + precheck | One integration GDS run green on CI (gds, precheck, gl_test) |
| M7 | X-init robustness | Regression subset passes with flops initialised all-0, all-1, random (≥3 seeds) |

Hardware for stretch goals (fine-delay output `FDLY`, ring oscillator, glitch events)
is **in** the single GDS, because software can be added after RTL freeze but silicon
cannot. Stretch *software* (phase channel, 1-Wire, WS2812, health library) comes after
freeze.

---

## 2. Key numbers (measured from PDK, not guessed)

Source: `ihp-sg13cmos5l` liberty at commit `e73adb40` (same as CI), slew 60 ps, load 6 fF.

| Cell | fast | typ | slow | area µm² |
|------|------|-----|------|----------|
| `buf_1` (rise/fall) | 58/58 ps | 82/83 ps | 119/119 ps | 7.26 |
| `dlygate4sd1_1` | 101/116 ps | 148/168 ps | 226/254 ps | 14.5 |
| `dlygate4sd3_1` | 269/276 ps | 384/399 ps | 590/620 ps | 16.3 |
| `dfrbpq_1` (flop w/ reset) | — | — | — | 49.0 |

Decisions derived from these:

- **Clock**: 50 MHz nominal (20 ns, matches `CLOCK_PERIOD`). TDC valid for f_clk ≥ ~45 MHz.
- **TDC tap cell**: `buf_1` (symmetric rise/fall → one calibration table, not two).
- **NTAPS = 384**: 384 × 58 ps = 22.3 ns > 20 ns at the fast corner (no wire load; real
  wires only make it longer). Resolution 58–119 ps before calibration.
- **Ring oscillator**: ~96 × `dlygate4sd3_1` + NAND enable. Half-period ≥ 25 ns at fast
  corner, so at most one RO edge per TDC window → no RO-clocked flops, no new clock domain.
- **All flops have reset** (every IHP flop has a reset pin; no area penalty).
- Die 1724 × 711 µm = 1.225 mm². Routing only to Metal4 → target synthesized cell area
  **≤ 50 % of core** (≤ ~600k µm²).

---

## 3. Architecture v0

```
 RP2350 ──SPI──► Host port ──► IMEM 64×20b (4 read ports) ──► Lane0..3
                    │  ▲                                      │ ▲
                    ▼  │                                      ▼ │
               Lane config regs, TX/RX FIFOs (4×16b each) ◄───┘ │
                                                                │
 pins ◄──► pin owner mux ◄──► lanes ◄── TDC ch0/ch1 events ◄── input mux ◄── pins / clk/2 / RO
 uo_out[6] ◄── FDLY line (384 taps + mux) ◄── owner lane
 timebase (16b, global), event flags (8, global)
```

### 3.1 Pins

| Pin | Use |
|-----|-----|
| `ui_in[7]` / `ui_in[6]` / `ui_in[5]` | Host SCK / MOSI / CS_N |
| `uo_out[7]` | Host MISO |
| `ui_in[4:0]` | Lane inputs P0–P4 (TDC-selectable) |
| `uo_out[6:0]` | Lane push-pull outputs P0–P6 (`uo_out[6]` may go through FDLY) |
| `uio[7:0]` | Lane bidir / open-drain P8–P15 (TDC-selectable) |

Unified lane pin index P0–P15: output P0–P7 = `uo_out`, P8–P15 = `uio_out`;
input P0–P7 = `ui_in`, P8–P15 = `uio_in`. `PINDIRS` only affects P8–P15.
Each output pin has a host-set **owner lane** (2 bits/pin); non-owners cannot drive it.
Reset state: all `uio_oe = 0`, all `uo_out = 0`.

### 3.2 Lane ISA (20-bit instruction)

`[19:16] opcode | [15:11] side-set/delay (split per lane, like PIO) | [10:0] args`

| Op | Name | Summary |
|----|------|---------|
| 0 | `JMP cond, addr` | always, !X, X--, !Y, Y--, X!=Y, PIN, !OSRE |
| 1 | `WAIT pol, src, idx` | GPIO, PIN, EVT, TDC (event ready), TIME (timebase reached X) |
| 2 | `IN src, n` | PINS, X, Y, NULL, TB, ISR, OSR |
| 3 | `OUT dst, n` | PINS, X, Y, NULL, PINDIRS, PC, ISR, FDLY |
| 4 | `PUSH`/`PULL` | iffull/ifempty, block |
| 5 | `MOV dst, op, src` | src adds TB, TDCC (coarse), TDCF (fine+flags, pops), EVTS, STATUS |
| 6 | `EVT set/clr k` | 8 global event flags for lane-to-lane triggering |
| 7 | `SET dst, imm5` | PINS, X, Y, PINDIRS |
| 8 | `ALU` | ADD/SUB X,Y and ADDI/SUBI imm5 (for time arithmetic) |
| 9–15 | reserved | illegal → lane halts, error flag set |

Datapath 16-bit (X, Y, OSR, ISR). Per-lane 16.8 fractional clock divider, wrap
top/bottom, autopush/autopull, side-set. Exact encoding → `docs/spec.md`.

### 3.3 TDC (×2 channels)

- Input mux: P0–P4, P8–P15, internal clk/2 toggle (period calibration), RO (code density).
- 384 `buf_1` taps → stage-1 flop → stage-2 flop (metastability) → 3-tap majority
  (bubble) → pipelined hierarchical priority encoder (12 × 32-bit groups).
- **Event generation uses tap 0 at cycle level** (tap0[n] ≠ tap0[n-1]) → exactly one
  event per edge, no duplicates. Fine = first transition in window `[0, WINDOW)`.
  If no transition found (boundary, or zero-delay gate sim) → `nofine` flag.
- Transitions without a tap-0 change → `GLITCH` event (pulse < 1 cycle).
- Event word: coarse = timebase (16 b), fine = {valid, pol, glitch, nofine, fine[8:0]}.
  Depth 1 + sticky overrun. Each channel is owned by one lane.
- Freeze: stage-2 hold → host reads raw 384-bit snapshot (48 bytes).
- Calibration runs on the host: period from clk/2 snapshot (distance between two
  transitions = taps per cycle → `WINDOW`), DNL from RO code-density histogram.

### 3.4 FDLY (fine-delay output)

`uo_out[6]` = owner lane output → 384 `buf_1` → 384:1 mux → pin. `OUT/MOV FDLY` sets the
tap. Software rule: change FDLY only when no edge is in flight (≥ 4 cycles after the last
edge on that pin).

### 3.5 Host port

SPI mode 0, MSB first, oversampled in `clk` domain (2-FF sync), f_SCK ≤ f_clk/10.
Commands: WRITE/READ IMEM (3 B/instr, auto-inc), WRITE/READ REG (16-bit, auto-inc),
FIFO WRITE/READ (per lane), TDC SNAPSHOT READ, ID read. Global regs: ID, CTRL (lane
enable/restart, timebase reset), STATUS, PIN_OWNER, EVT, TB. Per-lane and per-TDC config
blocks. Exact map → `docs/spec.md`.

### 3.6 Area estimate (to be replaced by local Yosys numbers)

| Block | µm² |
|-------|-----|
| IMEM 64×20 + 4 read ports | ~155k |
| 4 lanes | ~105k |
| FIFOs | ~33k |
| TDC ×2 (lines, sync flops, encoder, freeze) | ~135k |
| Snapshot read mux, FDLY, RO, pin mux, host port | ~45k |
| **Total** | **~470k (≈39 % of core)** |

Headroom knob: `IMEM_DEPTH` 64 → 128 (+~150k) if routing allows.

---

## 4. Toolchain

- `tools/vasm.py`: assembler. `.program`, `.side_set`, `.wrap_target/.wrap`, `.define`,
  `.lane` config (pins, clkdiv from target baud). Errors carry file:line and explain
  resource/timing limits (IMEM overflow, side-set width, delay overflow, clkdiv range).
  Output: JSON image (IMEM words + register writes).
- `tools/vernier/`: loader library with a `Transport` interface.
  `CocotbTransport` (simulation) is what every cocotb test uses → the toolchain is
  exercised by the whole regression. `MicroPythonTransport` for the RP2350 demo board.
- `programs/`: `uart_tx`, `uart_rx`, `spi_master`, `i2c_master`, `tdc_stream`.

---

## 5. Verification strategy

| Layer | Tool | What |
|-------|------|------|
| Unit | cocotb + Icarus | host port, regs, IMEM, FIFO, pin owner, TDC encoder |
| ISA | cocotb + Python ISS (golden model written from spec, independently of RTL) | directed per instruction + constrained-random programs, lockstep compare |
| Protocol | cocotb + independent bus models | UART (baud tolerance), SPI (4 modes), I2C (open-drain, ACK/NACK, clock stretching) |
| TDC | cocotb + behavioral delay line (`ifndef SYNTHESIS`, per-tap random delays) | monotonic, bubble injection, glitch, no duplicate events, calibration convergence |
| Netlist | Yosys (YoWASP, in `.venv`) + IHP cell models + Icarus | regression subset on mapped netlist |
| X-init | Verilator `+verilator+rand+reset+{0,1,2}` on generic netlist | smoke regression, 3+ seeds |
| CI | TT `gl_test` on post-PnR netlist | same subset (TDC fine values skipped: zero-delay models) |

Rule: tests are never weakened to get green. A failing test is fixed in RTL or the spec
is changed explicitly (with a note in `docs/spec.md`).

---

## 6. The one-GDS gate

Every push to `main` costs ~1 h+ of CI. Development happens on branch `dev`;
`gds.yaml` is restricted to `main` + `workflow_dispatch`. `test` and `docs` run on every
push (cheap).

Before the integration push, ALL of these must pass locally:

1. Full cocotb regression (RTL).
2. Verilator `--lint-only -Wall` clean (waivers documented inline).
3. Yosys synth against IHP typ liberty: area ≤ 50 % of core; TDC/FDLY/RO cell counts
   exactly as instantiated; no unexpected latches; `check -assert` clean.
4. Regression subset on the Yosys-mapped netlist (IHP cell models).
5. X-init runs (0 / 1 / random × 3 seeds).
6. `tt_tool.py` docs/info.yaml checks (pinout filled, `docs/info.md` sections present).
7. Custom SDC reviewed against LibreLane `base.sdc`; `RSZ_DONT_TOUCH_RX` covers
   `tdc_*`, `fdly_*`, `ro_*`; false paths on stage-1 flop D pins.

After the run: script checks post-PnR netlist (taps intact, no inserted buffers inside
chains), extracts per-tap delays from SPEF + liberty (Python, 3 corners) → feeds the
calibration model. Budget: 1 integration run + 1 contingency run.

---

## 7. Sub-agent plan (cocotb verification)

Each sub-agent owns distinct files; none edits `src/` RTL, `info.yaml`, or CI.
None writes outside the project folder (pip cache off, YoWASP cache redirected), none pushes.

| Agent | When | Owns | Task |
|-------|------|------|------|
| V0 infra | now (spec-independent) | `test/models/`, `test/harness/`, `scripts/` | UART/SPI/I2C bus models (with open-drain resolution on `uio`), local synth / netlist-sim / X-init scripts |
| V1 host | after spec.md | `test/test_host.py` | host port + register map + IMEM tests |
| V2 ISA | after spec.md | `test/iss/`, `test/test_isa.py` | golden ISS from spec, directed + random lockstep |
| V3 protocols | after lanes + vasm | `test/test_proto_*.py` | end-to-end UART/SPI/I2C |
| V4 TDC | after TDC RTL | `test/test_tdc.py`, `tools/calib/` | encoder, events, calibration model |

Main agent: spec, RTL, assembler, loader, integration, gate.

---

## 8. Schedule

| Date | Phase |
|------|-------|
| 12/31 | Plan (this), V0 dispatched, `spec.md` v1 |
| 1/1 – 1/3 | RTL: host port, regs, IMEM, lanes, pins; `vasm` + loader. V1, V2 running |
| 1/4 – 1/6 | RTL: TDC, FDLY, RO; programs UART/SPI/I2C. V3, V4 running |
| 1/7 – 1/8 | Local gate (section 6), area tuning (`IMEM_DEPTH`) |
| **1/9** | **Integration GDS run** |
| 1/10 – 1/11 | Post-run analysis; contingency run if needed |
| **1/12** | **RTL freeze** (tag `rtl-freeze`) |
| 1/12 – 1/15 | Post-freeze programs (1-Wire, WS2812), phase channel sim demo, health library, tap-delay extraction |
| 1/15 – 1/17 | Write-up, `docs/info.md`; **submit 1/17** |

---

## 9. Risks

| Risk | Mitigation |
|------|------------|
| Resizer / hold fix alters delay chains | `RSZ_DONT_TOUCH_RX`, false paths, post-run netlist check |
| Ring oscillator trips synth checks / STA loops | instantiated cells only (opaque to `check`), dont-touch; fallback: external async oscillator on Pmod for code density |
| Congestion (Metal4 max, 4-port IMEM mux) | area ≤ 50 %, `IMEM_DEPTH` knob, density tuning in contingency run |
| Host MISO timing at high SCK | spec limits f_SCK ≤ f_clk/10 |
| Zero-delay GL sim cannot see fine codes | `nofine` flag; fine checks only in RTL with behavioral delays |
| No silicon before judging | claims backed by STA/SPEF-derived tap delays + calibration model, stated as predictions |
