# formal/ — SymbiYosys checks of the RTL against docs/spec.md

Every job reads the real RTL from `src/` unchanged and checks it against properties
written from the spec (v1.6, §12 clarifications included). The harnesses only add
free inputs, assumptions, a reference model written from the spec, and assertions.

```
bash scripts/formal.sh                 # all jobs, 4 at a time, summary table, exit 1 on failure
bash scripts/formal.sh lane host:prove # one group (lane) or one group:task (host:prove)
bash scripts/formal.sh -j 8            # more parallel jobs
bash scripts/formal.sh --list          # job table (expected result, timeout)
FORMAL_TIMEOUT=60 bash scripts/formal.sh   # override every per-job timeout
python formal/vcdtab.py .cache/formal/lane_ewait/engine_0/trace.vcd m_pc m_ewait evt_set
                                       # print a counterexample trace as a table
```

Work directories and logs go to `.cache/formal/<group>_<task>/` and
`.cache/formal/<group>_<task>.log`. CI: `.github/workflows/formal.yaml` (manual
dispatch, and pushes to `main` that touch `src/`, `formal/`, `scripts/formal.sh`, the
two verified programs or the assembler).

## Results

Local run (macOS arm64, 8 cores, `-j 4`), Yosys 0.72 (YoWASP), z3 5.5.0:
all 18 jobs have their expected result, **total wall time 528 s**.

| Job | Mode | Depth | Result | Time |
|-----|------|-------|--------|------|
| `fifo:prove` | k-induction | 4 | proven | 4 s |
| `fifo:cover` | cover | 16 | all 6 covers reached | 4 s |
| `host:prove` | k-induction | 6 | proven | 6 s |
| `host:cover` | cover | 260 | all 8 covers reached | 17 s |
| `lane:prove` | k-induction | 2 | proven | 9 s |
| `lane:cover` | cover | 14 | all 24 covers reached | 9 s |
| `lane:ewait` | BMC | 12 | **fails (expected)**, see Findings 1 | 9 s |
| `lane:haltflag` | BMC | 12 | **fails (expected)**, see Findings 2 | 10 s |
| `top:comb` | k-induction, every state | 2 | proven | 88 s |
| `top:comb_cover` | cover, arbitrary start state | 4 | all 6 covers reached | 149 s |
| `top:reset` | k-induction | 4 | proven | 18 s |
| `top:reset_cover` | cover | 8 | reached | 14 s |
| `tdc:prove` | k-induction | 6 | proven | 70 s |
| `tdc:cover` | cover | 14 | all 5 covers reached | 32 s |
| `uart_tx:prove` | k-induction | 24 | proven | 459 s |
| `uart_tx:cover` | cover | 120 | all 4 covers reached (whole frame) | 133 s |
| `spi_master:prove` | k-induction | 24 | proven | 361 s |
| `spi_master:cover` | cover | 70 | both covers reached (whole frame) | 182 s |

"proven" means k-induction closed: the property holds in every reachable state, with no
bound on time. No job relies on a bounded result. The two xfail jobs are BMC on purpose:
they exist to produce a short counterexample from reset.

## What each job checks

### fifo — `vn_fifo` (lane TX/RX FIFO, 4 × 16)
All inputs free. An independent occupancy counter must equal `wp - rp` (always 0..4);
`empty`/`full` match it; push when full changes neither pointer nor any stored word;
pop when empty moves nothing; `clr` empties. Order: a word pushed at a free-chosen
cycle with a free value is at the head after exactly the words that were in front of
it have been popped, and `rdata` equals it then (magic-value tracking). Helper
invariant: the tracked word sits at `mem[rp + ahead]`.

### host — `vn_host` (SPI target, spec §2)
SCK, MOSI and CS_N are free, constrained to mode 0 traffic: SCK holds each level for
at least H = 3 clk (f_SCK ≤ f_clk/6, which contains the spec's f_clk/10), MOSI changes
only while SCK is low, CS_N falls only while SCK is low, CS_N may rise at any time.
`reg_rdata`, `rxf_rdata`, `rxf_empty`, `snap_byte` are free. A reference decoder with
its own 2-FF synchroniser decodes CMD / ARG / data and predicts every strobe:
- `imem_we` / `reg_we` / `txf_push` happen exactly 1 clk after the SCK rising edge that
  completes a word of WRITE_IMEM / WRITE_REG / TXF_WRITE and at no other time, with the
  spec address (IMEM mod 32, REG mod 256 auto-increment, TXF lane = ARG[1:0]) and data.
  So CS_N rising mid-word discards the partial word, and unknown commands (0x02
  included) write nothing. `reg_we_ctrl` = `reg_we` to address 0x01.
- MISO is 0 while the synchronised CS_N is high (at the pin: once CS_N has been high
  for 2 clk), during the CMD and ARG bytes, and for every non-read or unknown command.
- READ_REG / RXF_READ / TDC_SNAPSHOT: address / lane / channel / byte index are the spec
  ones when the data is fetched; the MISO bit is the fetched data, MSB first,
  big-endian, both at the synchronised rising edge and at the pin rising edge (where
  the host samples). Snapshot bytes after the 48th are 0.
- RXF_READ pops exactly at the first SCK rising edge of each word, or flags underflow
  if the FIFO was empty when the word was fetched (§12), and never otherwise.

About 40 helper invariants tie the reference decoder to the DUT state (`bitcnt`,
`phase`, `wacc`, `tx_sr`, `tx_next`, `rptr`, `pop_*`, ...). The cover task drives a
fixed SCK schedule (H = 3) with free MOSI and a free CS_N rise time, so the covers
(IMEM write, CTRL write, TXF push, RXF pop and underflow, MISO data bit, snapshot fetch,
partial-word abort) stay cheap while still satisfying the proof's assumptions.
With H = 2 the clk-domain checks still pass but the pin-level MISO check does not close
(MISO changes 3 clk after a pin falling edge).

### lane — `vn_lane` with every input free (spec §4, §5, §12)
IMEM read data (any program, even changing every cycle), pins, TB, EVT, TDC words, FIFO
host side, configuration writes, EN, RESTART, DIV_RST, FCLR are free. One assumption,
guaranteed by the top level: a CTRL pulse never coincides with a lane configuration
write. A reference decoder written from the spec computes legality, stall condition,
side-set and the divider tick from the lane's architectural state:
- divider: tick iff `div_acc + 256 ≥ DIV`; `div_acc` update incl. RESTART / DIV_RST
- prefetch: `pc` is last cycle's fetch address, `ir` that IMEM word or the forced
  instruction `{INSTR_HI, INSTR_LO}`
- illegal encodings (ops 9–15 and every illegal sub-encoding in §5): `halted` set, no
  change of PC / X / Y / ISR / OSR / counters / delay / pins, no EVT / FIFO / TDC / FDLY
  effect, no side-set
- stall (WAIT, IN autopush full, OUT autopull empty, PUSH/PULL block, EVT set-wait):
  only the side-set pins change, plus EVT[idx] and the hidden bit for the first
  set-wait attempt; PC.stalled set. A forced instruction that would stall has no effect
- RESTART: exactly the §4.3 state, X / Y / pins kept, and no same-cycle effect
- EN = 0, halted lane, delay tick: frozen (delay tick only decrements the counter);
  a forced instruction never decrements the delay counter
- commit: PC.stalled cleared, delay loaded, §4.4 next-PC rule for JMP (condition per
  §5.1, X/Y post-decrement) and every non-PC-writing instruction; EVT set / clear
  outputs exactly per §5.2 / §5.7 (WAIT evt pol=1 completion is a clear); TDC pop only
  by a committed MOV from TDCF0/1, and X receives the TDCF word (owner or not);
  FIFO push / pop only by committed instructions
- invariants: `isr_cnt`, `osr_cnt` ≤ 16

Covers: each opcode 0–8 commits in normal execution; each stall kind (WAIT, IN autopush
full, OUT autopull empty, PUSH block, PULL block, EVT set-wait phase 1 and 2, stall with
side-set) is reached; illegal halt; forced PC write; forced stall; RESTART during
execution; delay tick; TX pop in the same cycle as a host push.

### top — full `tt_um_garygaouw_vernier`
`comb` is checked in every state (arbitrary start state, rst_n high), so reachability
does not matter:
- pins (§1.1): for P0–P6 and P8–P15 the pin value / `uio_oe` equals the owner lane's
  `pin_out` / `pin_dir` selected by OWNER_LO/HI, so a non-owner lane cannot affect a pin;
  `uo_out[7]` is the host MISO; `uo_out[6]` is the owner value with FDLY.EN = 0
  (bypass) and, with the zero-delay cell model, also with FDLY.EN = 1
- EVT (§5.7, §3.1): next EVT = host write value if the host writes EVT, else per bit
  any lane set → 1, else any lane clear → 0, else unchanged
- TDC (§6.2): channel c is popped iff its OWNER lane pops it; TDCc overflow sets
  FLAGS.TDCc_OVR; a lane halt event sets FLAGS.HALT
- FDLY (§7): TAP write priority host > lowest-numbered lane

`reset`: rst_n low in the first cycle and free afterwards, CS_N held high: `uo_out`,
`uio_out`, `uio_oe` stay 0 forever (the 2-FF reset synchroniser is part of the model).

### tdc — one `vn_tdc` channel at full size (384 taps, 12 groups)
The delay-line buffers are free every cycle (`cells/cells_free.v`), so stage 1 samples
any 384-bit vector. EN, FREEZE, WINDOW, RISE/FALL/GLITCH_EN and pop are free; TB counts
up by 1 per clk. A reference written from §6.2 (majority bubble filter on stage 2, first
differing tap k in [1, W], edge / nofine / glitch cases, RISE/FALL/GLITCH_EN, FREEZE,
7-clk settle after EN) predicts every event (`ev_strobe`, `ev_glitch`) and its fine word;
TDCC = TB just after the stage-1 capture edge. Pending register: valid falls only on a
pop; while valid and not popped a new event is dropped (TDCC/TDCF unchanged) and raises
the overflow strobe; an event with a pop is accepted; TDCF reads 0 while not valid;
LAST_C/LAST_F follow every event. Stage 2 (the host snapshot) holds while FREEZE.

### uart_tx and spi_master — firmware × RTL (the showcase)
These two jobs prove that real programs from `programs/`, assembled by
`tools/vasm.py`, do what their protocol requires when they run on the real lane RTL.

`fw/gen_fw.py` assembles the program and writes `gen/<program>.vh` (IMEM words, lane
register writes in loader order, the `.init` instruction, final register values).
The harness then loads the lane exactly as the spec §10.2 loader does (lane registers,
forced `.init` instruction, RESTART, EN), with two changes: CLKDIV_INT and CLKDIV_FRAC
are symbolic (**any** value: INT 0..65535 where 0 means 65536, FRAC 0..255), and the
IMEM words the image does not write are symbolic constants. One TX FIFO word with a
symbolic 16-bit value is pushed at a symbolic cycle 0..7 after EN. All other lane inputs
(pins, TB, EVT, TDC, MISO) are free.

`uart_tx.vasm`, on TX = P0, for every byte and every divider:
- the line is high from the `.init` instruction until the start bit
- the start bit begins exactly 9 lane ticks after the word becomes visible
- start 0, data bits 0..7 LSB first, stop 1; each bit lasts exactly 8 lane ticks, where
  ticks come from an independent §4.2 divider model; with FRAC = 0 each bit also lasts
  exactly 8 × CLKDIV_INT clk (separate clk-counting check)
- the line stays high after the stop bit; the lane never halts and its PC never leaves
  the program

`spi_master.vasm` (SCK = P1, MOSI = P2, CS = P3, MISO = P9), for every byte, every MISO
waveform and every divider:
- idle CS high / SCK low; CS falls and rises only with SCK low
- exactly 8 SCK rising edges while CS is low; MOSI changes only while SCK is low and
  is stable across each rising edge, where it equals bit 7−i of the byte (MSB first)
- SCK high 2 ticks / low 2 ticks per bit, CS low 2 ticks before the first rising edge
- the RX FIFO receives exactly `{8'h00, b7..b0}`, b_i = MISO in the cycle the lane
  raised SCK for bit i; then idle again; never halts, PC stays in the program

Both are proven by k-induction (depth 24, the loader sequence is in the base case).
Because plain BMC would need about 100 × CLKDIV clk to see a frame, the harness states
the lane's architectural state as a function of the number of lane ticks since the push
(PC, delay, X, OSR, counters, ISR, pins, FIFO pointers, divider, configuration) and the
solver checks that this is inductive. The result holds for frames at any time and for
any divider, not only within a bound. The cover tasks (CLKDIV 1.0) show complete frames
for a chosen byte (and MISO pattern).

Sanity check: assembling `uart_tx.vasm` with `out_shr=0` (MSB first) makes the UART job
fail at the first data bit (BMC, step 30).

## Findings

### 1. `lane:ewait` — EVT set-wait hidden bit survives a PC write (spec §12)
§12: "`EVT set wait` keeps one hidden state bit (set already done); cleared on
completion, RESTART, or a PC write." In `src/vn_lane.v` the bit `ewait` is only updated
when `exec_norm` and only by the EVT instruction (`n_ewait` defaults to `ewait`), so a
PC write does not clear it.

Counterexample (12 steps from reset, `.cache/formal/lane_ewait/engine_0/trace.vcd`):
lane executes `evt set 1 wait` (0x60301) normally → EVT1 set, lane stalls, `ewait`=1;
host forces `jmp 16` (0x078D0) → PC = 16, `ewait` still 1. The next `evt set <i> wait`
the lane reaches skips the set and only waits for EVT[i] = 0, so it can complete without
ever raising its flag. The ISS (`test/iss/model.py`) clears the bit on a forced PC
write. A normal PC write with the bit set is possible only if the host rewrites the IMEM
word under a stalled lane; the job checks the forced case.
Confidence: high (direct reading of the RTL agrees with the trace).

### 2. `lane:haltflag` — a second illegal instruction does not raise FLAGS.HALT (§5.8)
§5.8: an illegal instruction "sets `halted`, sets `FLAGS.HALT[n]`". The RTL raises the
flag event only on the transition (`halt_evt <= !halted`). Trace (12 steps): illegal MOV
halts the lane (event raised); the host forces another illegal instruction (0xC3810)
while the lane is halted → no event. Visible only if the host cleared FLAGS.HALT (W1C)
in between. The ISS sets the flag every time. Confidence: high; impact low.

### Other observations (not failures)
- FREEZE takes effect on events one clk after the TCTRL write (the event stage uses the
  registered FREEZE); stage 2 holds from the next edge. The job checks "no event if
  FREEZE was set 2 clk ago". The spec does not define the exact cycle.
- TDCC is computed as `TB − 2` at the event stage. It equals "TB just after the stage-1
  capture edge" only if TB was not reset (TB_RST) during the 3-clk pipeline.
- MISO at the pin stays driven for 2 clk after CS_N rises (synchroniser latency); the
  spec says "0 while CS_N is high".

## Tooling notes

- Tools: `yowasp-sby`, `yowasp-yosys`, `yowasp-yosys-smtbmc` (package `yowasp-yosys`)
  and `z3` (package `z3-solver`), all in `.venv`. `sby` looks for `yosys`, `yosys-smtbmc`
  and `yosys-witness` on PATH; `scripts/formal.sh` passes
  `--yosys yowasp-yosys --smtbmc yowasp-yosys-smtbmc --witness yowasp-yosys-witness`
  instead of installing shims. No ABC or AIGER engine is available (YoWASP links ABC
  into yosys.wasm), so every job uses `smtbmc z3`.
- DUT internals are read through `(* keep *) wire m_*` in the harness, connected after
  `flatten` with `connect -nounset -set m_x \dut.x` (Yosys does not support hierarchical
  references). Without `-nounset`, `connect` detaches aliases of the wire and Yosys
  turns them into free inputs.
- Every script runs `proc -norom`: by default Yosys turns a `case` of constants (the
  generated firmware tables) into a ROM, and a ROM's contents are free state in the
  induction step.
- `cells/cells_wire.v`: hand-instantiated IHP cells as zero-delay wires, the ring
  oscillator's NAND output free (breaks the intentional loop). `cells/cells_free.v`:
  every delay-line buffer output free (TDC job).
- Asynchronous resets are modelled by SymbiYosys' `async2sync` (multiclock off).

## Limitations

- Cell models: delay lines are zero-delay (or free) and the FDLY path is only checked
  functionally; tap timing, DNL and the ring oscillator are outside formal (see
  `test/test_tdc.py`, `tools/calib`).
- Module-level harnesses (fifo, host, lane, tdc, firmware) check one module with free
  inputs; the top-level `comb` job checks the wiring between them. The firmware jobs
  check the lane's `pin_out`; that a pin reaches the chip pad is the `top:comb` result,
  and that the host loader produces the modelled register writes is the `host` result.
- The firmware jobs push one TX word; back-to-back frames are not checked. The SPI job
  checks MISO sampling in the lane's synchronised view (`pins_in`); the 2-FF pin
  synchroniser is why the program note asks for CLKDIV ≥ 2.
- The lane job does not check the data results of OUT / IN / MOV / SET / ALU (the ISS
  lockstep test covers them); it checks control, stalls, side effects and PC flow.
- Host timing is proven for SCK half-periods ≥ 3 clk; the host's read data (reg_rdata,
  RX FIFO, snapshot) is free, so the register map itself is not checked here.
- Covers for the top-level `comb` properties start from an arbitrary state (they show
  the antecedents are satisfiable, not that the states are reachable from reset).
