# Vernier — Write-up

**A reprogrammable protocol emulator with sub-cycle timestamps.**
Jane Street × Tiny Tapeout protocol emulator ASIC competition. IHP CMOS5L, 8×4
tiles, 50 MHz. Author: Gary Gao.

This page summarises the design and the evidence behind it; each section links to
the document with the details.

---

## 1. What it is

Vernier contains no fixed protocol logic. A host loads programs over an SPI port,
and four small state machines ("lanes") run them with exact, cycle-level timing.
The lanes follow the RP2040 PIO model: 20-bit instructions, side-set and delay
fields, shift registers with autopush/autopull, a fractional clock divider and
4-word FIFOs to the host.

Two features go beyond a PIO clone:

1. **Sub-cycle timestamps as instruction operands.** Two TDC channels, each a
   384-tap delay line sampled every clock, timestamp input edges with ~50–120 ps
   resolution depending on PVT (20 ns clock period). A lane waits for an edge
   with `wait 1 tdc 0` and reads the timestamp with `mov isr, tdcf0`, so
   measurements such as pulse width, phase or jitter run in firmware like any
   protocol.
2. **Calibration on the chip.** A clk/2 toggle and a free-running ring
   oscillator are selectable TDC sources. From them the host measures taps per
   clock period and each tap's width (code-density method) on the actual die and
   at the actual voltage and temperature.

Architecture and design decisions: [architecture.md](architecture.md). TDC:
[tdc.md](tdc.md).

## 2. Reprogrammability

All protocols are programs. The ones in `programs/`:

| Program | Words | Written after the RTL freeze |
|---------|-------|------------------------------|
| UART TX / RX | 4 / 8 | |
| SPI controller, modes 0/2 | 8 | |
| SPI controller, modes 1/3 | 8 | yes |
| I2C controller (up to ~384 kHz fast mode) | 9 | |
| 1-Wire controller | 4 | yes |
| WS2812 LED driver (original and V5 timing) | 4 | yes |
| SPI **target** (CS_N watched by a TDC channel) | 10 | yes |
| TDC pulse width with ps resolution | 10 | yes |
| TDC timestamp stream | 5 | |

The five programs marked "yes" were written against the frozen RTL. They did
not need a single hardware change, which is exactly how a new protocol gets added
to a fabricated chip. Each one was checked against a bus model written from the
protocol's datasheet by an author who had not seen the program.

Several protocols run at once, one lane each: the four original programs together
use 29 of the 32 IMEM words, and the four post-freeze programs 28 words. Both
combinations are in the regression.

Programmer's guide and a step-by-step tutorial: [isa.md](isa.md). Catalogue with
rates and limits: [programs.md](programs.md).

## 3. Verification

The spec (`docs/spec.md`) is the single contract. Every method checks the RTL
against something written independently from the spec:

| Method | Result |
|--------|--------|
| Cycle lockstep RTL vs a golden ISS, random programs with host events | 100 % of 382 reachable functional-coverage bins (the first generator reached 46.9 %) |
| Protocol tests vs datasheet bus models with timing windows | UART 9600 – 3.125 Mbaud, SPI modes 0–3 and target, I2C standard and fast mode, 1-Wire, WS2812 |
| Host-port fuzz with random CS_N aborts | 250 transactions × 3 seeds; caught 3/3 injected reference bugs |
| Formal (SymbiYosys, k-induction, unbounded) | FIFO, host port, lane control, pin ownership, EVT order, reset, full TDC channel |
| **Formal firmware × RTL** | `uart_tx.vasm` and `spi_master.vasm` produce correct frames on the lane RTL for every byte and every clock divider |
| Gate level | TT gl_test on the routed netlist; local netlist with 0 / 1 / random flop init |
| Signoff | TT flow: STA after extraction at 3 corners, DRC, LVS, antenna, precheck |

Every checker was shown to fail on an injected fault, so a pass means something.

The formal firmware proofs are the strongest result. A simulation shows one byte
at one baud rate. The proof covers all 256 bytes, every divider value (INT
1..65536, FRAC 0..255) and every start time, with the program and the hardware
checked together, as a user will run them.

The formal jobs found two real RTL deviations from the spec, both in corner cases
of the lane: a PC write not clearing the EVT set-wait state, and a repeated
illegal instruction not re-raising FLAGS.HALT. Both were fixed before the freeze.

Details, coverage tables and limits: [verification.md](verification.md).

## 4. Physical design

- **Timing at 50 MHz:** setup slack +0.2 ns at slow (1.08 V, 125 °C), +7.6 ns
  typical, +11.9 ns fast; hold is met at all corners.
- **Area:** 55 % of 8×4 tiles after place and route. Four lanes are 46 % of the
  cell area, the two TDCs 31 %.
- **Hand-built delay lines:** 1247 buffer and delay cells, dont-touch, with SDC
  false paths. Post-layout tap delays from the signoff SDF: 75 ps typical, 50 ps
  fast, 120 ps slow.

Closing timing took eight GDS runs, and two more after the last RTL fixes. Each failure, its root cause and its fix is in
the debug list ([status.md](status.md) §3). Two tools came out of that work: a
liberty-based path ranker (`scripts/sta.py`) and a CI job that runs the flow to
signoff STA with configuration overrides, several in parallel.

## 5. Using it

- **Simulation.** cocotb with the same `tools/vernier` library and loader as on
  hardware.
- **Demo board.** `tools/vernier/board/vernier_host.py` runs on the RP2350: it
  bit-bangs the host SPI port and speaks a line protocol on USB serial.
  `tools/vernier_cli.py` loads programs and moves data from the PC. The bridge's
  SPI engine is tested against the RTL; it has not run on hardware, because no
  CMOS5L chips exist yet.

Datasheet page for the shuttle: [info.md](info.md).

## 6. Limits

- **IMEM is 32 words,** shared by all lanes, so about four protocols fit at a time.
  A 64-word, 5-port flop IMEM did not route.
- **Fast corner TDC gap.** At the fast corner (1.32 V, −40 °C) the 384-tap line is
  shorter than the clock period, so about 5–8 % of edges lose their fine code at
  50 MHz. A clock of at least 55 MHz removes the gap.
- **60 MHz.** The demo board's default 60 MHz meets timing at typical conditions
  only. 50 MHz is signed off at all corners.
- **I2C at exactly 400 kHz.** The 9-instruction program misses tLOW by 60 ns; it is
  compliant up to about 384 kHz.

## 7. How it was built

One person with an AI coding agent. The human set the concept, chose among
architecture options and approved every GDS run and public change. The agent
wrote the RTL, tools, tests and documents. Independent sub-agents wrote the ISS,
the bus models and the formal properties from the spec, so each check had a
different author from the code it checked. See [ai_usage.md](ai_usage.md).
