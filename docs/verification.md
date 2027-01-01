# Vernier — Verification

This document describes how Vernier was verified, what each method checks, the
results, and what none of them covers. Every number here comes from a run that
can be repeated with the commands in §8.

## 1. Strategy

The design has one contract, `docs/spec.md`. Every verification method checks
the RTL against the spec through something written independently of the RTL.

```mermaid
flowchart TB
    SPEC["docs/spec.md<br/>(contract)"]
    SPEC --> ISS["Golden ISS<br/>test/iss"]
    SPEC --> MOD["Bus models from datasheets<br/>test/models"]
    SPEC --> FV["Formal properties<br/>formal/"]
    SPEC --> REF["Host-port reference<br/>test_host_fuzz"]
    RTL["RTL<br/>src/"]
    ISS -- "cycle lockstep,<br/>random programs" --> RTL
    MOD -- "protocol timing<br/>windows" --> RTL
    FV -- "k-induction /<br/>cover" --> RTL
    REF -- "random transactions<br/>with aborts" --> RTL
    RTL --> GL["Gate-level netlist<br/>(TT flow)"]
    GL -- "GL tests,<br/>0/1/random flop init" --> OK["signoff"]
```

| Layer | Checks | Tool |
|-------|--------|------|
| ISS lockstep | every architectural register of every lane, every cycle, on random and directed programs | cocotb + Python ISS |
| Protocol tests | real programs from `programs/` against bus models written from datasheets, with timing windows | cocotb |
| Host-port fuzz | random transactions, aborts at random bits, against a Python reference of spec §2/§3 | cocotb |
| Formal | properties proven for all inputs and all time (k-induction), including two firmware programs on the lane RTL | SymbiYosys, z3 |
| Functional coverage | 385 bins over opcodes, sub-encodings, stalls, side-set, host events | ISS sampler |
| Gate level | synthesised netlist, behaviourally equal, with 0 / 1 / random flop start values | Icarus (TT gl_test), Verilator |
| Physical | signoff STA after extraction, DRC, LVS, antenna, TT precheck | LibreLane, KLayout |

## 2. Golden ISS and lockstep

`test/iss` is an instruction-set simulator written from the spec by a separate
author who did not see the RTL. `test/test_isa.py` runs the RTL and the ISS side
by side:

- **Same inputs.** The ISS sees the same pin inputs and the same host
  transactions, at the same clock edges. The host-write latency is measured once
  per run, so the ISS applies each write at the edge the RTL does.
- **Full comparison every cycle.** Each cycle the test compares every lane's PC,
  X, Y, ISR, OSR, counters, delay, halted and stalled flags, pins, pin
  directions, FIFO contents and the event flags. The first difference stops the
  test and prints both states.
- **Random programs.** `test/harness/isa_gen.py` (generator v2) deals
  sub-encodings from shuffled decks, so every opcode variant appears. It runs
  several candidate programs on the ISS and keeps the one that adds the most new
  coverage bins. It also inserts host events while the lanes run: forced
  instructions, RESTART with a new START, EVT writes, TX refills, and RX reads
  whose data is checked.
- **Reproducible.** `ISA_SEED=s ISA_PROGRAM=i` regenerates and runs one failing
  program.
- **The harness can fail.** `test_isa_harness_detects_faults` runs the same
  lockstep against a deliberately wrong ISS (`add x, imm` adds imm + 1) and
  requires a mismatch.

**Coverage** (`test/coverage/isa_cov.py`, `scripts/coverage.sh`). The sampler
defines 385 bins, of which 382 are reachable. The three that are not reachable
by construction: TDC waits, because the ISS has no delay line; and an autopull
followed by an OUT stall, which spec §5.4 makes impossible.

| Generator | Seed | Programs × cycles | Bins covered |
|-----------|------|-------------------|--------------|
| v1 (first version) | 1 | 50 × 2000 | 179 / 382 (46.9 %) |
| v2 (default) | 1 | 50 × 2000 | 381 / 382 (99.7 %) |
| v2 | 2 | 50 × 2000 | 382 / 382 (100 %) |
| v2, long run | 3 | 150 × 4000 | 382 / 382 (100 %) |
| directed tests only | — | — | 125 / 382 (32.7 %) |

The v1 generator never reached forced instructions, illegal-instruction halts,
RESTART during execution, most of the 273 MOV combinations, or `wait time`
stalls. Measuring coverage is what showed this gap.

## 3. Protocol tests against independent bus models

Each program in `programs/` is assembled by `tools/vasm.py`, loaded through the
host port by the same loader a user would run, and checked by a bus model. The
models were written from the protocol datasheets by an author who did not see
the programs, and they check timing windows (minimum and maximum times), not
only bit values.

| Protocol | Model checks (source) | Result |
|----------|-----------------------|--------|
| UART TX/RX | 8N1 framing, mid-bit sampling, per-edge deviation ≤ 5 % of a bit | 9600 to 3.125 Mbaud, 11 rates; RX also with the sender 2 % slow and 2 % fast |
| SPI controller | CPOL/CPHA definition; MISO/MOSI setup and hold; CS lead and lag | modes 0–3; a program run against a target in the other phase must fail, and does |
| I2C controller | standard and fast mode tables: tLOW, tHIGH, tSU;DAT, tHD;DAT, start/stop | passes at 95 kHz and 375 kHz; at 400 kHz tLOW is 1240 ns < 1300 ns, and the test asserts this limit |
| 1-Wire | DS18B20 datasheet: tRSTL, presence window, tSLOT, tLOW0/1, tRDV, tREC | reset/presence with extreme devices, READ ROM with CRC8, scratchpad, MATCH ROM, no device |
| WS2812 | WS2812B (±150 ns) and WS2812B-V5 tables, reset ≥ 50 / 280 µs | both variants; a too-short gap is reported as an error |
| SPI target | mode-0 controller, MISO setup 10 ns / hold 5 ns | 2.5 and 3.125 MHz pass; 4.17 MHz fails, as predicted |
| TDC pulse width | stimulus with ps phases | error rms 33 ps (τ = 82 ps) |

Concurrency: the four original programs run together (29 of 32 words), and
separately the four programs written after the freeze run together (28 words),
each lane checked by its own model.

The bus models have their own self-tests (`make models-selftest`, 23 tests).
These drive each model with a reference waveform and with deliberately wrong
ones, which the model must reject.

## 4. Host-port fuzz

`test/test_host_fuzz.py` sends 250 random transactions per seed. It covers all
commands including unknown ones. 30 % of the transactions are aborted by CS_N at
a random bit, the SCK rate is random up to f_clk/10, and CS timing and clock
phase are random. A Python reference of spec §2/§3 predicts every MISO bit. At
the end the test compares all 256 registers, every RX FIFO, FLAGS, and the IMEM
contents (checked by executing them).

To show the test is not vacuous, three bugs were injected into the reference
model:

- RXF popping only on complete words;
- a wrong snapshot byte 49;
- TX FIFO data off by one bit.

The fuzz test caught all three.

## 5. Formal verification

`formal/` contains SymbiYosys jobs that read the unchanged RTL. Each harness adds
free inputs, assumptions and a reference written from the spec (details:
`formal/README.md`). "Proven" means k-induction closed, so the property holds in
every reachable state without a time bound.

| Job | What is proven |
|-----|----------------|
| `fifo` | occupancy, flags, no change on push-when-full / pop-when-empty, data order (magic-value tracking) |
| `host` | every IMEM/REG/TXF write strobe occurs exactly one clock after the SCK edge that completes the word, with the spec address and data, and at no other time (so aborts discard partial words); MISO is 0 outside read data; RXF pops at the first SCK rise of each word |
| `lane` | all inputs free, including IMEM contents: illegal encodings halt with no side effect; stalls change only side-set pins (and the documented EVT first phase); RESTART gives the §4.3 state; EN = 0 freezes; next-PC rule; EVT, FIFO and TDC pop side effects only on commit |
| `top:comb` | from any state: each pin equals its owner lane's output (no other lane can affect it), `uo_out[7]` is MISO, EVT update order, TDC pop only by the owner, overflow and halt flags, FDLY write priority |
| `top:reset` | after reset, with CS_N high, all outputs and output enables stay 0 forever |
| `tdc` | full 384-tap channel with free tap samples: every event and fine word per §6.2 (bubble filter, window, edge / glitch / nofine, filters, FREEZE, 7-clk settle), pending register and overflow |
| `uart_tx` | **firmware × RTL**: `programs/uart_tx.vasm` on the lane RTL sends start bit, 8 data bits LSB first and stop bit, each exactly 8 lane ticks, for every byte and every clock divider (INT 1..65536, FRAC 0..255) |
| `spi_master` | **firmware × RTL**: `programs/spi_master.vasm` produces a correct mode-0 frame for every byte, every MISO waveform and every divider, and pushes exactly the sampled MISO byte |

Cover jobs show each antecedent is reachable, for example every opcode, every
stall kind, and complete UART and SPI frames. This rules out vacuous passes.
As a sanity check, assembling `uart_tx.vasm` with the wrong shift direction
makes the UART proof fail at the first data bit.

The firmware proofs are the strongest result. A simulation checks one byte at
one baud rate; these jobs cover all 256 bytes, every divider value and every
start time. They check the program and the hardware together, as the user will
run them.

**Findings.** The formal jobs found two places where the RTL did not follow the
spec. Both were fixed in the RTL before the freeze (§7).

## 6. Gate level and X-initialisation

- **TT gate-level test.** The Tiny Tapeout `gl_test` job runs `test/test_gl.py`
  on the netlist after place and route, with the PDK cell models. It passes on
  the final GDS.
- **Local gate level.** `scripts/gl_local.sh` runs the same tests on a local
  Yosys netlist before a GDS run is started.
- **X-initialisation.** Flops on silicon start at unknown values.
  `scripts/xinit.sh` turns the RTL into a generic netlist, compiles it with
  Verilator and runs the host and gate-level tests with every flop starting at
  all 0, all 1, and three random seeds (5 modes × 24 tests, all pass). Icarus is
  not used for this because it is X-optimistic: `if (x)` takes a branch, so a
  test could pass on X. A design that relies on an unreset flop fails some of
  these modes.

## 7. Bugs found, by method

| Bug | Found by | Fix |
|-----|----------|-----|
| RXF read lost the last word of each read | host-port tests | pop at the first SCK rise of the word (spec v1.2) |
| Multiple drivers | elaborated-RTL check in `scripts/synth.sh` | single driver |
| A forced PC write did not clear the hidden EVT set-wait bit, so a later `evt set … wait` could complete without setting its flag | formal `lane:ewait` | cleared on every committed PC write |
| A second illegal instruction while halted did not raise FLAGS.HALT again | formal `lane:haltflag` | flag event on every illegal instruction |
| ISS returned a stale TDC fine word when no event was pending | the sub-agent writing the post-freeze programs (ISS unit test) | ISS fixed; the RTL was correct |
| Test harness started a second clock on re-initialisation | order-dependent UART sweep failure | `start_clock` reuses the running clock |
| Timing: host decode through the execute cone, IMEM read in the decode cycle, optimistic post-GRT estimate | signoff STA of GDS runs 3–7 | see `docs/architecture.md` §4 and `docs/status.md` §3 |

## 8. Reproducing

```sh
source scripts/env.sh
cd test && make                         # RTL regression, all cocotb modules
cd test && make models-selftest         # bus-model self-tests
python -m pytest -q test/iss_tests tools/tests tools/calib/tests   # ISS, assembler, tools
bash scripts/formal.sh                  # all formal jobs (~9 min on 8 cores)
bash scripts/coverage.sh -n 150 -c 4000 -s 3   # ISA coverage, long run
bash scripts/gl_local.sh test_gl        # gate level on a local netlist
bash scripts/xinit.sh test_gl,test_host # 0 / 1 / random flop initialisation
```

CI runs the RTL regression, the pytest suites and the model self-tests on every
push (`test.yaml`), the formal jobs on changes to `src/` or `formal/`
(`formal.yaml`), and the Tiny Tapeout GDS, gate-level test and precheck on
changes to `src/` (`gds.yaml`).

## 9. What is not verified

- **Silicon.** No CMOS5L chips exist yet. The demo-board bridge is tested
  against the RTL, not on hardware.
- **Delay-line timing in formal.** Formal uses zero-delay or free cell models.
  Tap delays, DNL and the ring oscillator are covered by simulation with
  behavioural delays (`test/test_tdc.py`) and by the post-layout SDF
  (`docs/tdc.md` §4), not by proof.
- **Metastability.** The two-flop synchronisers and TDC stage 2 are standard
  structures; their MTBF is not analysed.
- **Data results of every instruction in formal.** The `lane` job checks
  control, stalls and side effects. The data results of OUT, IN, MOV, SET and ALU
  are checked by the ISS lockstep, not by proof.
- **Shared misreadings.** The ISS, the models and the properties were written
  from the same spec. If the spec is ambiguous, they can agree on a wrong
  reading. The §12 clarifications record every ambiguity found so far.
