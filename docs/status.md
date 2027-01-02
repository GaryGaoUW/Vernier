# Vernier — Project Status

See `docs/spec.md` (v1.6) for the programming model and `docs/plan.md` for scope and
verification strategy (the schedule section there is out of date; IMEM is 32 words).

## 1. Summary

- RTL complete per spec v1.6: 4 lanes, 32×20 IMEM (lane prefetch register), SPI host
  port, 2×384-tap TDC, FDLY, ring oscillator. Two lane corner cases fixed after the
  formal run (R6, R7 below); tag `rtl-freeze` marks the final RTL.
- Toolchain: `tools/vasm.py`, `tools/vernier` (loader, register table, cocotb and
  demo-board transports, `trace.py`), `tools/vernier/board` (RP2350 bridge),
  `tools/vernier_cli.py`, `tools/calib` (TDC calibration, post-layout tap delays).
- Programs: 11 in `programs/` (`docs/programs.md`); 5 written after the RTL freeze.
- Verification (`docs/verification.md`): RTL regression (cocotb, all modules), ISS
  and tool unit tests, bus-model self-tests, formal (`formal/`, 16 jobs), ISA coverage
  100 % of reachable bins, gate level and X-initialisation.
- CI: `test` (regression + unit + model self-tests), `docs`, `formal`, and `gds`
  (harden, gl_test, precheck).

## 2. GDS result

Passing on commit ed95ee7, tag `rtl-freeze` (harden, gl_test, viewer and precheck).

| Corner | Setup WS | Hold WS |
|--------|----------|---------|
| slow 1.08 V 125 °C | +0.196 ns | +0.713 ns |
| typ 1.20 V 25 °C | +7.567 ns | +0.348 ns |
| fast 1.32 V −40 °C | +11.887 ns | +0.120 ns |

0 setup/hold violations, Magic DRC 0, LVS clean, antenna check pass; utilization
55.5 %, 109 224 instances. Remaining warnings: max slew (against the 1.0 ns design cap,
below the 2.5 ns library limit) and 1 max-cap net.

## 3. Debug list

Issues found during development, with root cause and fix.

### Physical design

| # | Symptom | Root cause | Fix |
|---|---------|------------|-----|
| P1 | Global placement fails, 90 % area | `SYNTH_STRATEGY` DELAY 4: ABC buffering/duplication | `AREA 0` |
| P2 | 172-level logic path | Yosys resource sharing chained the 4 lanes' shifters | `SYNTH_SHARE_RESOURCES: false` |
| P3 | Detailed routing fails, Metal3 at 99 % | 5-port 64-word flop IMEM ≈ 1/3 of routing demand | IMEM 32 words, host IMEM read removed (spec v1.5) |
| P4 | Signoff setup slow −12.2 ns | Minimum-size gates on 1.5–2 mm wires, no repair after global routing | Post-GRT repair + timing, 500 µm max wire, timing-driven placement, lane prefetch register (v1.6) |
| P5 | `RSZ-3006` in post-GPL repair | Buffer inserted before a dont-touch delay-line input (`ro_en`) | Dont-touch also covers the nets driving the delay lines |
| P6 | Signoff setup slow −6.5 ns | Host write decode → RESTART → whole execute cone in one cycle | RESTART applied at the end of the cone; registered CTRL strobe; lane divider compare precomputed; forced instruction loaded into `ir` |
| P7 | Signoff setup slow −4.9 ns, hold fast −0.08 ns, while post-GRT STA showed +3.7 ns | Parasitics estimated from global routes ~8.6 ns optimistic on weak gates driving long nets (e.g. 0.19 pF estimated vs 0.27 pF extracted, 4.7 ns slew) | `MAX_TRANSITION_CONSTRAINT` 1.0 ns, resizer setup margin 2.0 ns, hold margin 0.2 ns |
| P8 | Signoff setup still failing at slow corner only | Placement, CTS and resizer optimised around the typ default corner | `DEFAULT_CORNER` slow (a variant with tighter slew/margins but typ default corner still failed: −1.09 ns) |
| P9 | Signoff setup slow −3.1 ns after the R6/R7 fixes | Path from the pin synchroniser through the WAIT pin condition (rotate of the IN window, then a 16:1 mux), stall, next PC and the IMEM read mux; five config-only variants stayed negative (best −1.25 ns) | WAIT pin indexed directly as `pins_in[IN_BASE + idx]` (same function, one mux level for the late pin value) |
| P10 | Fast hold −0.135 ns (27 endpoints) with template hold margins; hold margin 0.2 ns gave slow setup −1.4 ns | Too little hold margin leaves fast-corner reg-to-reg paths short; too much puts hold buffers on the slow-corner setup path | `PL_TARGET_DENSITY_PCT` 65 (slow setup −0.32 → +1.30 ns) and hold margins 0.15 ns: slow setup +0.196 ns, fast hold +0.120 ns |

### RTL and specification

| # | Symptom | Root cause | Fix |
|---|---------|------------|-----|
| R1 | Host RXF read lost one word at the end of every read | Pop happened when the word was loaded | Pop at the first SCK rising edge of the word (spec v1.2) |
| R2 | Multiple drivers reported by synthesis | Found by the elaborated-RTL check in `scripts/synth.sh` | Single driver per signal |
| R3 | Yosys 0.72 crash in `fsm_extract` | Tool bug triggered by small counters in `vn_host.v` | FSM extraction disabled on those counters; `--nofsm` option |
| R4 | TDC events right after enable | Delay line settling after EN rises | Events blanked for 7 clk after EN (spec v1.4) |
| R5 | I2C master at 100 kHz exactly on the limit | Timing margin of the 9-instruction program | Default 95 kHz |
| R6 | A lane moved out of `evt set … wait` by a host PC write could complete the next set-wait without setting its flag | The hidden set-wait bit was only updated by the EVT instruction (found by formal `lane`) | Every committed PC write clears it (spec §12) |
| R7 | A second illegal instruction on a halted lane did not set FLAGS.HALT again | Flag event raised only on the halt transition (found by formal `lane`) | Event on every illegal instruction (spec §5.8) |
| R8 | ISS returned a stale TDC fine word when no event was pending | ISS deviation from spec §12 (RTL correct) | ISS fixed |

### Verification and CI

| # | Symptom | Root cause | Fix |
|---|---------|------------|-----|
| V1 | CI tests fail depending on order | `uio` testbench drivers kept state between tests | Reset the drivers before each test |
| V2 | TDC LUT error 27.0 ps vs 25 ps threshold in CI only | Ubuntu's Icarus 12.0 differs from the Icarus 13.0 used by gl_test | CI uses Icarus 13.0 |
| V3 | Post-GRT STA does not predict signoff timing | See P7 | `sta.yaml` can run to `OpenROAD.STAPostPNR` with config overrides |
| V4 | UART sweep failed at 921600 Bd only when run after other rates | Test helpers started a second `Clock` on `clk` at each bring-up | `start_clock` reuses the running clock |
| V5 | Random ISA programs reached 46.9 % of coverage bins | First generator never produced forced instructions, halts, RESTART, most MOV forms | Coverage-directed generator v2: 100 % of 382 reachable bins |

## 4. Reproducing the checks

```
source scripts/env.sh
bash scripts/synth.sh                  # CI-equivalent synthesis; area and hand-cell count
python scripts/sta.py --corner slow    # quick path ranking (no wire model, not signoff)
bash scripts/gl_local.sh test_gl       # gate-level smoke test on the local netlist
bash scripts/xinit.sh test_gl,test_host
bash scripts/check_docs.sh
cd test && make                        # full RTL regression (~30 min)
bash scripts/formal.sh                 # formal jobs (~7 min)
bash scripts/coverage.sh               # ISA functional coverage
```

Signoff-quality timing without a full GDS run (~1.5–2 h, variants can run in parallel):
```
gh workflow run sta.yaml --ref main -f to=OpenROAD.STAPostPNR \
  -f label=<name> -f overrides='{"KEY": value}'
```

## 5. Known limitations

- `tools/vernier` `CocotbTransport` writes `ui_in` directly; tests that also drive
  `ui_in` from models use `SharedUiTransport` in `test/proto_common.py`.
- `test/tb.v` always dumps `test/tb.fst`; parallel runs overwrite each other's waveform.
- `scripts/sta.py` has no wire-length model; it ranks paths, it does not sign off.

## 6. Next steps

1. Submission (deadline 2027-01-18 23:59 AoE).
2. Hardware bring-up once CMOS5L chips exist: run `tools/vernier/board` on the demo
   board, measure tap delays with `tools/calib`, compare with `docs/tdc.md` §4.
