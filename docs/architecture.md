# Vernier — Architecture

Vernier is a reprogrammable protocol engine for the Tiny Tapeout IHP CMOS5L
shuttle (8×4 tiles, 50 MHz). No protocol is fixed in silicon. UART, SPI, I2C,
1-Wire, WS2812 and the others are short programs that a host loads over an SPI
port after power-up. The engine follows the RP2040 PIO model: four small state
machines ("lanes") with deterministic one-instruction-per-tick timing. Two
additions set it apart:

- **Sub-cycle timestamps.** Two TDC channels, each with a 384-tap delay line,
  timestamp input edges with ~50–120 ps resolution depending on PVT, well below
  the 20 ns clock period. Lanes read the timestamps as instruction operands.
- **On-chip calibration.** A clk/2 toggle and a free-running ring oscillator
  let the host measure the delay line on the actual chip (`docs/tdc.md`).

This document describes the blocks and the reasons behind the main design
decisions. The normative contract is `docs/spec.md`; the instruction set and
assembler are in `docs/isa.md`; the programs are in `docs/programs.md`.

---

## 1. Block diagram

```mermaid
flowchart TB
    subgraph pins["Tiny Tapeout pins"]
        UI["ui_in[7:0]"]
        UO["uo_out[7:0]"]
        UIO["uio[7:0]"]
    end
    UI -- "[7:5] SCK MOSI CS_N" --> HOST["Host port<br/>SPI target, mode 0"]
    HOST -- "MISO" --> UO
    HOST <--> REGS["Global registers<br/>CTRL FSTAT FLAGS OWNER EVT TB FDLY RO"]
    HOST -- "write" --> IMEM["IMEM<br/>32 × 20 bit, flops"]
    IMEM -- "4 read ports" --> L0["Lane 0"] & L1["Lane 1"] & L2["Lane 2"] & L3["Lane 3"]
    HOST <-- "TX / RX FIFOs" --> L0 & L1 & L2 & L3
    UI & UIO --> SYNC["2-FF synchroniser"] --> L0 & L1 & L2 & L3
    L0 & L1 & L2 & L3 --> MUX["Pin mux<br/>owner lane per pin"]
    MUX --> UO & UIO
    L0 & L1 & L2 & L3 <--> EVT["8 event flags"]
    UI & UIO --> TDC["TDC × 2<br/>384-tap lines"]
    RO["Ring oscillator"] --> TDC
    TDC <--> L0 & L1 & L2 & L3
    MUX -- "P6" --> FDLY["FDLY<br/>384-tap fine delay"] --> UO
```

## 2. Blocks

### 2.1 Lanes

Each lane is a 20-bit-instruction state machine with:

- **Registers:**
  - PC (5 bit)
  - X and Y scratch registers (16 bit)
  - input and output shift registers ISR/OSR with bit counters
  - a 5-bit delay counter
  - its own 16-bit `pin_out` and `pin_dir`
- **FIFOs:** a 4-word TX FIFO (host → lane) and RX FIFO (lane → host).
- **Clock divider:** 16.8 fixed point, so a lane can tick at
  `f_clk / (INT + FRAC/256)`. For example, 115200 baud × 8 ticks per bit gives a
  divider of 54.254 and a −0.0008 % rate error.
- **Side-set and delay:** every instruction has a 5-bit field shared between
  side-set bits, which drive up to 5 pins in the same tick, and a delay of up to
  31 extra ticks when no side-set is used. Pulse widths are therefore exact
  without separate wait instructions.
- **Wrap:** `WRAP_TOP` and `WRAP_BOTTOM` make a loop without a jump instruction.
- **Execution rule:** one instruction per tick. An instruction either completes
  or stalls with no side effect other than side-set. This makes the timing of a
  program a function of the program alone.

The instruction set (`docs/isa.md`, spec §5) has JMP with 8 conditions, WAIT,
IN, OUT, PUSH/PULL, MOV, EVT, SET and a small ALU. WAIT can wait on a pin, an
event flag, a TDC event or the 16-bit timebase reaching a value.

**Prefetch.** Each lane keeps the instruction at its next PC in an instruction
register (`ir`). The register is loaded every cycle from `IMEM[pc_d]`, where
`pc_d` is the PC the lane will hold after the current edge. The IMEM read mux and
the execute logic therefore sit in different clock cycles. The cost is that a
host IMEM write reaches a lane one cycle later (spec §12). Programs are loaded
with the lanes stopped, so this is not visible in practice.

### 2.2 Instruction memory

IMEM is 32 words of 20 bits, built from flip-flops and shared by all four lanes.
It has four read ports (one per lane) and one write port (host).

| Option | Why not |
|--------|---------|
| IHP SRAM macro | The available macros do not offer four read ports, and all four lanes read every cycle. Time-multiplexing one port would need a 4× faster clock. |
| 64 words of flops (first design) | Five ports of 64 × 20 bits made IMEM about a third of the chip's routing demand. Metal3 reached 99 % and detailed routing failed. |
| 48 words | The routing margin would have been too thin to rely on. |
| **32 words** | Routes cleanly. All four original protocols fit together in 29 words; the four protocols written after the freeze fit in 28. |

The host can write IMEM but not read it back; the read port was removed with the
64-word design. Tests check IMEM contents by executing them (`tools/vernier/trace.py`).

### 2.3 Host port

- **Bus:** SPI mode 0 on `ui_in[7]` SCK, `ui_in[6]` MOSI, `ui_in[5]` CS_N and
  `uo_out[7]` MISO, with f_SCK ≤ f_clk/10 (5 MHz at 50 MHz).
- **Transaction format:** a command byte, an argument byte, then data. The
  commands write IMEM, write and read registers, push a lane's TX FIFO, pop its RX
  FIFO, and read a 384-tap TDC snapshot.
- **Aborts:** a CS_N rising edge aborts a transaction at any bit, and partial words
  are discarded. The host-port fuzz test checks this at random bit positions.
- **Timing fix:** the host's register-write decode reaches every lane. A RESTART
  pulse from the CTRL register is applied at the end of the lane's execute logic,
  not at its input, and the CTRL strobe is registered. Both changes keep the host
  decode out of the lane's critical path (see §4).

### 2.4 Pins

- **Lane pin space:** 16 pins. P0–P6 are outputs on `uo_out[6:0]`. P8–P15 are the
  bidirectional `uio` pins. Inputs P0–P7 come from `ui_in`.
- **Ownership:** each output pin has an owner lane (the `OWNER_LO`/`OWNER_HI`
  registers). Only the owner's `pin_out`/`pin_dir` reaches the pin, so lanes
  cannot fight over a pin.
- **Input synchroniser:** all inputs pass a 2-FF synchroniser, so a lane sees a pin
  change 2 clocks later. The TDC taps its inputs before the synchroniser.
- **Open drain:** emulated by keeping `pin_out = 0` and toggling `pin_dir`
  (I2C, 1-Wire).

### 2.5 Events and timebase

Eight global event flags let lanes synchronise without the host: `EVT set`,
`EVT clear`, `EVT set … wait` and `WAIT evt`. When several lanes write a flag in
the same cycle the order is fixed: clears first, then sets, then a host write to
the EVT register. A free-running 16-bit timebase `TB` is readable by lanes and is
the coarse part of TDC timestamps. `WAIT time` stalls until `TB` reaches X, which
gives absolute-time scheduling.

### 2.6 TDC, FDLY and ring oscillator

See `docs/tdc.md`.

- **TDC.** Two channels. Each samples a 384-cell `buf_1` delay line with two flop
  stages, applies a majority bubble filter, and produces edge and glitch events
  with coarse and fine timestamps.
- **FDLY.** A separate 384-tap line on `uo_out[6]` delays an output edge by a
  programmable number of taps (about 80 ps each at typical conditions).
- **Ring oscillator.** 96 delay cells plus a NAND enable. It is the uncorrelated
  source for code-density calibration.

All delay-line cells are instantiated by hand and kept out of resizing and timing
(dont-touch plus SDC false paths). Synthesis keeps all 1247 buffer and delay cells,
and the post-layout SDF contains every tap of every line.

## 3. Area

The core area is 1.208 mm² (8×4 tiles). Synthesis (Yosys, ABC `AREA 0`, typical
liberty) maps the design to 509,786 µm² of cells, 42.2 % of the core. Per block,
from a hierarchical synthesis (which is 3 % larger than the flattened one):

| Block | Cell area | Share |
|-------|-----------|-------|
| 4 lanes (incl. 8 FIFOs) | 240,700 µm² | 45.8 % |
| 2 TDC channels (incl. 768 line cells) | 165,100 µm² | 31.4 % |
| Top level: IMEM (640 flops + 4 read muxes), registers, pin mux | 95,700 µm² | 18.2 % |
| Host port | 12,200 µm² | 2.3 % |
| FDLY | 8,700 µm² | 1.7 % |
| Synchronisers, reset, ring oscillator | 3,500 µm² | 0.7 % |

After place and route, utilisation is 55.5 % (109,224 instances). Timing repair
added 144,054 µm² of buffers, and the clock tree 21,419 µm²; the design has
4399 flip-flops.

## 4. Timing closure

The clock is 50 MHz. Final signoff STA (OpenSTA after parasitic extraction):

| Corner | Setup slack | Hold slack |
|--------|-------------|------------|
| slow 1.08 V 125 °C | +0.196 ns | +0.713 ns |
| typ 1.20 V 25 °C | +7.567 ns | +0.348 ns |
| fast 1.32 V −40 °C | +11.887 ns | +0.120 ns |

At 60 MHz (the demo board's default project clock) the design meets timing at
typical conditions, with about +4.2 ns of slack, but not at the slow corner.

Closing timing took eight GDS runs, and two more after the last RTL fixes; the
debug list in `docs/status.md` §3 (P1–P10) gives each failure and its fix. The main lessons:

- **Synthesis.** `SYNTH_STRATEGY AREA 0` avoided the area blow-up of delay-oriented
  ABC scripts (90 % utilisation). Resource sharing had to be disabled: it merged
  the four lanes' shifters into one 172-level path.
- **RTL.** The critical paths were the host write decode driving RESTART through
  the whole execute cone, and the lane's IMEM read feeding its decoder in the same
  cycle. The prefetch register, RESTART applied at the end of the cone, a
  registered CTRL strobe, and a precomputed clock-divider compare fixed them.
  Late in the project the WAIT pin condition (rotate the IN window, then select a
  pin) was rewritten to index the pins directly, so the late pin value passes one
  mux level. `scripts/sta.py` is a liberty-based path ranker used to find these
  paths without a full GDS run.
- **Physical design.** The estimated parasitics after global routing were about
  8.6 ns optimistic on weak gates driving long nets. Capping the transition time
  at 1.0 ns, giving the resizer a 2 ns setup margin, and setting the default
  corner to slow (so placement, CTS and repair optimise the corner that fails)
  closed the gap. The final placement density is 65 % and the hold margin 0.15 ns:
  at 0.1 ns fast-corner hold fails, at 0.2 ns the hold buffers cost slow-corner
  setup. `sta.yaml` runs the flow to signoff STA (about 1.5 h instead of
  3.5 h), and several configurations can run in parallel.

## 5. What we would change

- **A longer TDC line or a higher clock.** At the fast corner the 384-tap line
  (18.5–19.1 ns) is shorter than the 20 ns period, so ~5–8 % of edges lose their
  fine code. 420 taps, or a clock of at least 55 MHz, would cover a full period at
  every corner.
- **More instruction memory.** 32 words fit four protocols at a time. A
  multi-bank IMEM with one read port per bank, with lanes assigned to banks, would
  allow more words at the same routing cost.
- **Two wait sources per lane.** The SPI target program uses a TDC channel as a
  second edge detector for CS_N, because WAIT takes one condition. A "wait on pin
  A or pin B" form would free the TDC channel.
