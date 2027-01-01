# Vernier — Use of AI tools

The competition asks entrants to describe how they used AI. Vernier was built by
one person (Gary Gao) working with an AI coding agent (Kiro). This document
says who did what, how the work was organised so that AI-written verification
could catch AI-written bugs, and where that worked and where it did not.

## 1. Division of work

| Area | Human | AI agent |
|------|-------|----------|
| Concept | The idea: a firmware-driven protocol engine with a calibrated on-chip sub-cycle time-domain engine. The must-have list: reprogrammability, toolchain, TDC with PVT calibration, health metrics, multi-lane concurrency, gate-level simulation with 0/1/random flop init. | Review of the concept: TDC risks (dont-touch cells, placement, metastability, source-mux jitter), area budget, protocol choice. |
| Architecture | Chose among the options presented, for example a PIO-style 4-lane engine over a barrel CPU with SRAM, and cutting IMEM from 64 to 32 words after routing failed. | Proposed the options with their trade-offs; wrote `docs/spec.md`. |
| RTL, assembler, host library, programs | Reviewed. | Wrote. |
| Verification | Set the acceptance rules: nothing counts as done without a test run, and GDS runs are batched because each one costs hours. | Wrote the testbenches, models, ISS, formal properties and coverage; ran them. |
| Physical design | Approved each GDS run and every destructive or outward-facing action: pushes, history rewrites, deletions. | Diagnosed each failed run from the LibreLane logs and proposed the fix. |
| Documentation | Reviewed. | Drafted. |

## 2. How the work was organised

**Spec as the contract.** Every behaviour is written down in `docs/spec.md`
before it is implemented. The RTL, the instruction-set simulator, the assembler
and the tests are all checked against the spec, not against each other. When
two of them disagreed, the spec decided, and the disagreement was logged in its
change log or in the §12 clarifications.

**Independent authors.** The AI agent can start sub-agents, each with a fresh
context. These were used to get independent implementations of the same spec:

| Artefact | Written from | Not shown |
|----------|--------------|-----------|
| Golden ISS (`test/iss`) | the spec | the RTL |
| Bus models (`test/models`: UART, SPI, I2C, 1-Wire, WS2812, SPI controller) | protocol datasheets (timing windows, not bit values only) | the programs under test |
| Formal properties (`formal/`) | the spec | — (they read the RTL they prove things about) |
| Protocol programs written after the RTL freeze | the frozen spec | — |

The lockstep test runs the RTL and the ISS side by side on random programs and
compares every architectural register every cycle. A bug has to be made twice,
the same way, by two authors who never saw each other's code before it can pass.

**Tests that must be able to fail.** Each checker was shown to detect an
injected fault:

- `test_isa_harness_detects_faults` runs the lockstep against a deliberately
  wrong ISS.
- The host-port fuzz test was run against three deliberately wrong reference
  models and caught all three.
- The SPI tests run a program against a target in the wrong clock phase and
  require the check to fail.

**External ground truth.** Timing and physical claims come from the Tiny
Tapeout flow itself: LibreLane signoff STA after parasitic extraction, Magic
DRC, LVS, and the TT precheck. They do not come from the agent's estimates.

## 3. What the process caught

Findings where one part of the process caught a mistake made in another:

- **Lost RX word.** The host RX FIFO read lost one word at the end of every
  read: the pop happened when the word was loaded. The host-port tests found it,
  and the fix went into spec v1.2.
- **ISS vs spec.** The ISS returned a stale TDC fine word when no event was
  pending, where the spec says it reads 0. The sub-agent writing the post-freeze
  programs found this; the RTL was correct.
- **Test-harness clock.** The test harness started a second clock on the same
  signal when a test re-initialised the bench. A sub-agent found it through an
  order-dependent failure, and it was fixed in `tools/vernier/sim.py`.
- **Optimistic timing estimate.** The agent's early timing estimate was wrong by
  8.6 ns. Post-global-routing STA predicted +3.7 ns of slack at the slow corner;
  signoff after extraction gave −4.9 ns. After that, signoff-quality STA runs
  (`sta.yaml` to `OpenROAD.STAPostPNR`) replaced the mid-flow numbers.
- **Limits reported, not hidden.** The I2C fast-mode test showed that the
  9-instruction program misses tLOW by 60 ns at exactly 400 kHz. The test
  asserts the limit instead of loosening the check.
- **Stray files.** A script bug under zsh made the agent's environment setup
  write caches outside the project folder. It turned up in an audit the human
  asked for, and the script now refuses to run outside the project.

## 4. Limits

- **Shared blind spots.** AI-written tests and AI-written RTL can share
  misreadings of the spec. The independence above reduces this but does not
  remove it. The formal properties and the datasheet-derived bus models are the
  main checks that do not depend on the agent's reading of its own code.
- **No silicon yet.** CMOS5L chips do not exist yet. The demo-board bridge
  (`tools/vernier/board/`) is tested against the RTL, not on hardware.
- **Human review** covered design decisions, test results and every change to
  the repository's public history. It did not cover every line of RTL.
