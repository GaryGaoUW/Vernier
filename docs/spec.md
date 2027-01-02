# Vernier — Architecture Specification v1

Status: v1.6 (2026-12-31). Changes since v1 are listed in §11. This document is the contract between RTL, the golden
model (ISS), the assembler, and all tests. Any behaviour change goes here first.
Notation: `[a:b]` bit ranges, `0x` hex, all registers 16-bit unless stated.

---

## 1. Global

| Item | Value |
|------|-------|
| Clock | `clk`, 50 MHz nominal. Everything is synchronous to `clk`. |
| Reset | `rst_n` low = reset. Asynchronous assert, synchronous de-assert (2-FF reset synchroniser). Every flop has a reset value. |
| `ena` | Ignored. |
| Parameters | `IMEM_DEPTH = 32` (5-bit PC), `NLANES = 4`, `FIFO_DEPTH = 4`, `NTAPS = 384`, `NTDC = 2`. |

### 1.1 Pins

Lane pin index P0–P15:

| P | Input | Output | Direction |
|---|-------|--------|-----------|
| P0–P4 | `ui_in[0..4]` | `uo_out[0..4]` | output only |
| P5, P6 | `ui_in[5..6]` (host CS_N, MOSI) | `uo_out[5..6]` | output only; `uo_out[6]` can go through FDLY |
| P7 | `ui_in[7]` (host SCK) | **none** — `uo_out[7]` is host MISO | — |
| P8–P15 | `uio_in[0..7]` | `uio_out[0..7]` | `uio_oe[k]` = PINDIR of P(8+k) |

- Lane inputs pass a 2-FF synchroniser: a lane sees a pin change 2 clk later.
  (TDC inputs are NOT synchronised; see §6.)
- Each output pin P0–P6, P8–P15 has an **owner lane** (§4.1). Pin value = owner lane's
  `pin_out[p]`; `uio_oe[k]` = owner lane's `pin_dir[8+k]`. Non-owners cannot affect a pin.
- Each lane holds its own `pin_out[15:0]` and `pin_dir[15:0]` registers (reset 0).
  `pin_dir[7:0]` exist but have no effect.
- Open-drain emulation (I2C, 1-Wire): keep `pin_out=0` and toggle `pin_dir`.
- After reset: `uo_out = 0`, `uio_out = 0`, `uio_oe = 0`.

### 1.2 Timebase

`TB[15:0]` increments by 1 every `clk`, wraps. Reset to 0 by `rst_n` or `CTRL.TB_RST`.
A lane instruction that reads TB in cycle *n* sees the value TB had at the start of
cycle *n* (the register output).

---

## 2. Host port (SPI target)

- Pins: `ui_in[7]` SCK, `ui_in[6]` MOSI, `ui_in[5]` CS_N, `uo_out[7]` MISO.
- SPI mode 0 (CPOL=0, CPHA=0), MSB first. SCK/MOSI/CS_N are 2-FF synchronised and
  edge-detected in the `clk` domain. **f_SCK ≤ f_clk / 10.**
- MISO changes after SCK falling edges; it is 0 while CS_N is high and during command and
  address bytes.
- CS_N falling edge starts a transaction; CS_N rising edge aborts/ends it at any point.
  Partial words are discarded (a write takes effect only when its last byte is complete).
- Every transaction: `CMD` byte, `ARG` byte, then a stream of data. Data words are
  big-endian. Addresses auto-increment per word.
- Read data for the first word is fetched when the ARG byte completes; no dummy byte.

| CMD | Name | ARG | Data |
|-----|------|-----|------|
| 0x01 | WRITE_IMEM | start address (mod IMEM_DEPTH) | 3 bytes/instruction; bits [23:20] ignored |
| 0x03 | WRITE_REG | start register address | 2 bytes/register |
| 0x04 | READ_REG | start register address | 2 bytes/register out |
| 0x05 | TXF_WRITE | lane (0–3) | 2 bytes/word pushed into lane's TX FIFO. Full → word dropped, `FLAGS.TXOVF[lane]` set |
| 0x06 | RXF_READ | lane (0–3) | 2 bytes/word popped from lane's RX FIFO. The pop happens at the first SCK rising edge of the word (a word whose first bit is never clocked is not popped). Empty → 0x0000 returned, nothing popped, `FLAGS.RXUNF[lane]` set |
| 0x07 | TDC_SNAPSHOT | channel (0–1) | 48 bytes out: byte *k* bit *j* = stage-2 tap *8k+j* |

- Unknown CMD: rest of the transaction ignored, MISO = 0.
- Register address auto-increment wraps 0xFF → 0x00. Unmapped registers read 0,
  writes ignored. Write-only fields read 0.
- Bytes after the 48th snapshot byte read 0.

---

## 3. Register map

### 3.1 Global (0x00–0x0F)

| Addr | Name | Access | Fields (reset 0 unless noted) |
|------|------|--------|-------------------------------|
| 0x00 | ID | R | `0x5601` |
| 0x01 | CTRL | RW / W1P | [3:0] `EN` lane enable (RW). W1P (write-1 pulse, read 0): [7:4] `RESTART`, [11:8] `FCLR` (clear both FIFOs of lane), [12] `TB_RST`, [13] `DIV_RST` (reset clock-divider accumulators of all lanes) |
| 0x02 | FSTAT | R | [3:0] RX not empty, [7:4] RX full, [11:8] TX empty (reset 1s), [15:12] TX full |
| 0x03 | FLAGS | R / W1C | [3:0] `TXOVF`, [7:4] `RXUNF`, [11:8] `HALT` (lane hit illegal opcode), [12] `TDC0_OVR`, [13] `TDC1_OVR` |
| 0x04 | OWNER_LO | RW | owner lane of P0–P7, 2 bits each, P0 at [1:0] |
| 0x05 | OWNER_HI | RW | owner lane of P8–P15, P8 at [1:0] |
| 0x06 | EVT | RW | [7:0] global event flags. Host write replaces the value (applied after lane ops in that cycle) |
| 0x07 | TB | R | timebase |
| 0x08 | FDLY | RW | [8:0] `TAP`, [15] `EN` (0 = bypass) |
| 0x09 | RO | RW | [0] ring oscillator enable |

Write order inside one cycle for the same field: host write wins over lane writes.

### 3.2 Lane *n* (base `0x10 + 0x10·n`)

| Off | Name | Access | Fields |
|-----|------|--------|--------|
| +0 | CLKDIV_INT | RW | [15:0] integer part; 0 means 65536. Reset 1 |
| +1 | CLKDIV_FRAC | RW | [7:0] fractional part (/256). Reset 0 |
| +2 | EXECCTRL | RW | [5:0] `WRAP_TOP` (reset 31), [11:6] `WRAP_BOTTOM`, [15:12] `JMP_PIN`. Only the low 5 bits of each WRAP field are used (mod IMEM_DEPTH); all bits read back as written |
| +3 | SHIFTCTRL | RW | [0] `AUTOPUSH`, [1] `AUTOPULL`, [2] `IN_SHR` (1 = shift right), [3] `OUT_SHR`, [8:4] `PUSH_THR`, [13:9] `PULL_THR`, [14] `SIDE_EN`, [15] `SIDE_PINDIR` |
| +4 | PINCTRL0 | RW | [3:0] `OUT_BASE`, [8:4] `OUT_COUNT` (0–16), [12:9] `SET_BASE`, [15:13] `SET_COUNT` (0–5) |
| +5 | PINCTRL1 | RW | [3:0] `IN_BASE`, [7:4] `SIDE_BASE`, [10:8] `SIDE_COUNT` (0–5, includes enable bit) |
| +6 | START | RW | [4:0] PC loaded on restart |
| +7 | PC | R | [4:0] PC, [8] stalled, [9] halted |
| +8 | INSTR_HI | RW | [3:0] = bits [19:16] of the forced instruction (held) |
| +9 | INSTR_LO | W | bits [15:0]; **the write triggers** the forced instruction {INSTR_HI, INSTR_LO} (§5.9) |
| +A | X | R | X register (debug) |
| +B | Y | R | Y register (debug) |

Thresholds: a `PUSH_THR`/`PULL_THR` value of 0 or > 16 means 16. `OUT_COUNT` > 16 means 16.
`SET_COUNT` > 5 means 5. `SIDE_COUNT` > 5 means 5.

### 3.3 TDC channel *c* (base `0x50 + 0x08·c`)

| Off | Name | Access | Fields |
|-----|------|--------|--------|
| +0 | TCTRL | RW | [3:0] `SRC`, [4] `EN`, [6:5] `OWNER` lane, [7] `FREEZE`, [8] `RISE_EN` (reset 1), [9] `FALL_EN` (reset 1), [10] `GLITCH_EN` (reset 1) |
| +1 | WINDOW | RW | [8:0] fine window W (reset 383) |
| +2 | EVCOUNT | R | events reported (wraps), cleared when EN goes 0→1 |
| +3 | GLCOUNT | R | glitch events (wraps), cleared when EN goes 0→1 |
| +4 | LAST_C | R | coarse of most recent event |
| +5 | LAST_F | R | fine word of most recent event (does not pop) |

`SRC`: 0–4 = `ui_in[0..4]`, 5 = internal clk/2 toggle, 6 = ring oscillator,
7 = constant 0, 8–15 = `uio_in[0..7]`.

---

## 4. Lane architecture

### 4.1 State

| State | Width | Reset |
|-------|-------|-------|
| PC | 5 | 0 |
| X, Y | 16 each | 0 |
| ISR, OSR | 16 each | 0 |
| isr_cnt | 0–16 | 0 |
| osr_cnt | 0–16 | 16 (empty) |
| delay counter | 5 | 0 |
| div_acc | 25 | 0 |
| pin_out, pin_dir | 16 each | 0 |
| halted | 1 | 0 |
| TX FIFO (host→lane), RX FIFO (lane→host) | 4 × 16 each | empty |

### 4.2 Clock divider (lane tick)

`DIV = CLKDIV_INT·256 + CLKDIV_FRAC` (INT = 0 → 65536·256). Every `clk` while `EN`:
`div_acc += 256; if (div_acc ≥ DIV) { tick; div_acc −= DIV; }`.
With DIV = 256 the lane ticks every cycle. Writing CLKDIV does not reset div_acc.

### 4.3 Execution

On each tick (EN=1, not halted):
1. If delay counter > 0: decrement, nothing else.
2. Else execute `IMEM[PC]`:
   - **Side-set** (if present in the instruction) is applied this tick, even if the
     instruction stalls.
   - If the instruction **stalls**: no other state change; retried on the next tick.
   - Else: perform effects, set delay counter = delay field, update PC (§4.4).

`RESTART[n]` pulse (applied at the clock edge of the CTRL write; any execution in
that cycle, including a forced instruction, is suppressed): PC←START, isr_cnt←0, ISR←0, osr_cnt←16, OSR←0, delay←0,
div_acc←0, halted←0. X, Y, pins and FIFOs unchanged. Applies even if EN=0.
`EN=0` freezes the lane (state held, pins held).

### 4.4 Next PC

If the instruction wrote the PC (taken JMP, OUT PC, MOV PC): new PC as written.
Else if PC == WRAP_TOP: PC ← WRAP_BOTTOM. Else PC ← (PC + 1) mod IMEM_DEPTH.

### 4.5 Side-set and delay field

Bits [15:11] of every instruction. Let S = SIDE_COUNT. The top S bits are side-set,
the low 5−S bits are delay (max 2^(5−S) − 1 extra ticks).
If `SIDE_EN`: the MSB of the side field is an enable; if 0, no side-set this
instruction; the remaining S−1 bits are data. Otherwise all S bits are data.
Side-set data bit *i* → `pin_out[(SIDE_BASE+i) mod 16]` (or `pin_dir` if `SIDE_PINDIR`).
If an instruction and side-set write the same pin in the same tick, **side-set wins**.

### 4.6 Pin groups (all indices mod 16)

- IN pins: bit *i* = synchronised input P[(IN_BASE+i) mod 16].
- OUT pins: `OUT_COUNT` pins from `OUT_BASE`.
- SET pins: `SET_COUNT` pins from `SET_BASE`.

---

## 5. Instruction set (20-bit)

```
 19   16 15        11 10                                   0
+-------+------------+--------------------------------------+
|  op   | side/delay |               args                    |
+-------+------------+--------------------------------------+
```

Reserved arg bits must be 0 (assembler emits 0; hardware ignores them).
`n` (bit count, 5 bits) value 0 means 16; values 17–31 mean 16.

### 5.1 op 0 — JMP
`[10:8] cond`, `[4:0] addr` (bit 5 reserved, ignored).

| cond | Mnemonic | Taken when |
|------|----------|------------|
| 0 | (always) | always |
| 1 | `!x` | X == 0 |
| 2 | `x--` | X != 0 (before decrement). X is decremented whether taken or not |
| 3 | `!y` | Y == 0 |
| 4 | `y--` | Y != 0 (before decrement); Y always decremented |
| 5 | `x!=y` | X != Y |
| 6 | `pin` | synchronised input P[JMP_PIN] == 1 |
| 7 | `!osre` | osr_cnt < PULL_THR |

Never stalls.

### 5.2 op 1 — WAIT
`[10] pol`, `[9:7] src`, `[3:0] idx`. Stalls until the condition holds.

| src | Mnemonic | Condition |
|-----|----------|-----------|
| 0 | `gpio` | P[idx] == pol |
| 1 | `pin` | P[(IN_BASE+idx) mod 16] == pol |
| 2 | `evt` | EVT[idx[2:0]] == pol. If pol=1, the flag is cleared when the wait completes |
| 3 | `tdc` | channel idx[0] event-valid == pol |
| 4 | `time` | pol ignored: (TB − X) mod 2^16 < 2^15 (TB has reached X) |
| 5–7 | — | illegal |

### 5.3 op 2 — IN
`[10:8] src`, `[4:0] n`. src: 0 PINS, 1 X, 2 Y, 3 NULL (zeros), 4 TB, 5 illegal, 6 ISR, 7 OSR.
`d = src[n−1:0]`.
Left (`IN_SHR`=0): `ISR = (ISR << n) | d`. Right: `ISR = (ISR >> n) | (d << (16−n))`.
`isr_cnt = min(16, isr_cnt + n)`.
Autopush: if `AUTOPUSH` and the new isr_cnt ≥ PUSH_THR: requires RX FIFO not full —
if full the IN **stalls** (no change). Otherwise the new ISR is pushed, ISR←0, isr_cnt←0.

### 5.4 op 3 — OUT
`[10:8] dst`, `[4:0] n`.
Autopull first: if `AUTOPULL` and osr_cnt ≥ PULL_THR: if TX FIFO empty → **stall**;
else OSR←pop, osr_cnt←0, then continue in the same tick.
Right (`OUT_SHR`=1): `d = OSR[n−1:0]`, `OSR >>= n`. Left: `d = OSR[15:16−n]`, `OSR <<= n`.
`osr_cnt = min(16, osr_cnt + n)`.

| dst | Effect |
|-----|--------|
| 0 PINS | OUT pins ← d (pin *i* of the group gets d bit *i*; at most min(n, OUT_COUNT) pins) |
| 1 X / 2 Y | ← d (zero-extended) |
| 3 NULL | discard |
| 4 PINDIRS | pin_dir of OUT pins ← d |
| 5 PC | PC ← d[4:0] |
| 6 ISR | ISR ← d, isr_cnt ← n |
| 7 FDLY | global FDLY.TAP ← d[8:0] (§7 priority) |

### 5.5 op 4 — PUSH / PULL
`[10] 0=PUSH 1=PULL`, `[9] iffull/ifempty`, `[8] block`.
- PUSH: if `iffull` and isr_cnt < PUSH_THR → no-op. If RX full: block → stall; else drop
  (ISR still cleared). Otherwise RX←ISR. Then ISR←0, isr_cnt←0.
- PULL: if `ifempty` and osr_cnt < PULL_THR → no-op. If TX empty: block → stall; else
  OSR←X. Otherwise OSR←pop. Then osr_cnt←0.

### 5.6 op 5 — MOV
`[10:8] dst`, `[7:6] op`, `[4:0] src`. `v = op(src)`; op: 0 none, 1 invert (`~`),
2 bit-reverse (16-bit), 3 illegal.

| src | Value |
|-----|-------|
| 0 PINS | IN pins (16 bits) |
| 1 X, 2 Y | |
| 3 NULL | 0 |
| 4 STATUS | [0] TX FIFO not empty, [1] RX FIFO not full, others 0 |
| 5 ISR, 6 OSR | |
| 7 TB | timebase |
| 8 TDCC0 / 10 TDCC1 | coarse of channel 0/1 pending event |
| 9 TDCF0 / 11 TDCF1 | fine word of channel 0/1 pending event; **pops** (clears valid) |
| 12 EVTS | {8'b0, EVT[7:0]} |
| 13–31 | illegal |

| dst | Effect |
|-----|--------|
| 0 PINS | OUT pins ← v |
| 1 X / 2 Y | ← v |
| 3 FDLY | FDLY.TAP ← v[8:0] |
| 4 PC | PC ← v[4:0] |
| 5 ISR | ISR ← v, isr_cnt ← 0 |
| 6 OSR | OSR ← v, osr_cnt ← 0 |
| 7 | illegal |

### 5.7 op 6 — EVT
`[10] 0=set 1=clear`, `[9] wait`, `[2:0] idx`.
Set: EVT[idx]←1; with `wait`, after setting, stall until EVT[idx]==0 (the set happens
once, on the first tick). Clear: EVT[idx]←0 (`wait` ignored).
Same cycle, several lanes: all clears applied, then all sets (set wins); then a host
write to the EVT register (if any) replaces the result.

### 5.8 op 7 — SET, op 8 — ALU
SET: `[10:8] dst`, `[4:0] imm`. dst: 0 PINS (SET pins ← imm), 1 X ← imm, 2 Y ← imm,
4 PINDIRS (pin_dir of SET pins ← imm); 3, 5–7 illegal.

ALU: `[10:8] fn`, `[4:0] imm` (all mod 2^16):
0 `X←X+Y`, 1 `X←X−Y`, 2 `X←X+imm`, 3 `X←X−imm`, 4 `Y←Y+imm`, 5 `Y←Y−imm`, 6–7 illegal.

Ops 9–15 and any "illegal" encoding above: the lane sets `halted`, sets `FLAGS.HALT[n]`,
and stops executing (no effects). Cleared by RESTART.

### 5.9 Forced instruction (INSTR register)

Host write to lane INSTR_LO (write takes effect at clock edge *e*): the instruction
{INSTR_HI[3:0], INSTR_LO} executes once in the cycle after *e*, regardless of EN,
divider, delay counter or halted. In that cycle the lane's normal execution is
suppressed: a tick that occurs is lost (delay counter not decremented), while div_acc
still advances. Side-set applies; delay field ignored.
If it would stall, it is discarded with no effect. JMP/OUT PC/MOV PC set the PC;
otherwise the PC is unchanged. An illegal instruction halts the lane.

---

## 6. TDC (2 channels)

### 6.1 Datapath

```
SRC mux & EN gate ─► tap0 ─buf─► tap1 ─buf─► … ─► tap383     (sg13cmos5l_buf_1, hand-instantiated)
                      │           │                 │
                    s1[0]       s1[1]   …        s1[383]       stage-1 flops (clk)
                    s2[0]       s2[1]   …        s2[383]       stage-2 flops; hold while FREEZE
```

Bubble filter: `m[i] = maj(s2[i−1], s2[i], s2[i+1])` for 1 ≤ i ≤ 382; `m[0]=s2[0]`,
`m[383]=s2[383]`.

### 6.2 Events (evaluated every clk, using m and m0_prev = m[0] of the previous cycle)

Let `k` = smallest i in [1, W] with m[i] ≠ m[0] (W = WINDOW), or none.

| Case | Event | fine | pol | flags |
|------|-------|------|-----|-------|
| m[0] ≠ m0_prev, k exists | edge | k | m[0] | — |
| m[0] ≠ m0_prev, no k | edge | 0 | m[0] | `nofine` |
| m[0] = m0_prev, k exists, GLITCH_EN | glitch | k | m[k] | `glitch` |
| otherwise | none | | | |

Edges are reported only if RISE_EN (pol=1) / FALL_EN (pol=0) allow. No events are
generated during the first 7 clk after EN rises (the gated line is settling), so
enabling a channel on a high input does not report an edge.
`fine` counts taps between the edge and the sampling clock edge, so the edge time is
`t = coarse·T_clk − fine·τ + C` (τ = tap delay, C = constant pipeline offset).
**Glitch detection is only meaningful after the host sets W ≤ taps per clock period.**

Event word (16 bit, `TDCF`): [15] valid, [14] pol, [13] glitch, [12] nofine, [11:9] 0,
[8:0] fine. `TDCC` = value of the TB register immediately after the clock edge at which stage-1
captured the edge (fixed pipeline offset compensated in RTL).

Pending event register: 1 deep. Only the channel's `OWNER` lane can pop it
(`MOV …, TDCFc` from another lane returns the word without popping). While `FREEZE`=1
no events are generated. New event while valid → dropped, `FLAGS.TDCn_OVR` set.
EVCOUNT/GLCOUNT/LAST_C/LAST_F update on every detected event (including dropped).
Event latency from stage-1 capture to `valid`: L = 3 cycles (measured in
`test/test_tdc.py::test_fine_accuracy`; LAST_*/EVCOUNT update at the same edge).

### 6.3 Calibration sources

- SRC=5, clk/2 toggle: a flop that toggles every clk. The line holds one transition at
  (T − t_launch)/τ (two only if the line is longer than one period), where t_launch is
  the toggle flop + source mux delay. Gives a fixed reference and its drift with PVT.
- SRC=6, ring oscillator: free-running, uncorrelated to clk → code-density histogram
  (per-tap width, DNL, and taps per period = number of populated codes).
- Calibration should run with W = 383 and GLITCH_EN = 0; for normal use set W to the
  calibrated taps per period (no single W avoids both `nofine` in the last partial tap
  and false glitches from the previous cycle's edge).
- EVCOUNT counts all reported events, glitch events included.
- While EN = 0 (and for 7 clk after it rises) no events are generated, so disabling a
  channel on a high input does not report a falling edge.

---

## 7. FDLY (fine delay output on `uo_out[6]`)

`FDLY.EN=0`: `uo_out[6]` = owner pin value. `FDLY.EN=1`: owner pin value → 384 × `buf_1`
→ 384:1 mux selected by TAP (0 = chain input) → `uo_out[6]`.
Software rule: change TAP only when no edge is in flight (≥ 4 clk after the last edge).
TAP > 383 behaves as 383. Write priority in one cycle: host register write, then the
lowest-numbered lane.

## 8. Ring oscillator

96 × `sg13cmos5l_dlygate4sd3_1` + 1 NAND enable stage (hand-instantiated,
dont-touch). Enabled by `RO[0]`. Its only load is the TDC source mux.

---

## 9. Implementation notes for synthesis/PnR

- Hand-instantiated cells live in `src/vn_cells.v` wrappers. With define
  `VERNIER_BEHAV` (RTL simulation only) the wrappers are behavioural with `#` delays
  (configurable per instance for DNL tests); otherwise they instantiate PDK cells.
- `RSZ_DONT_TOUCH_RX` must match all `tdc_*`, `fdly_*`, `ro_*` nets/instances.
- SDC: false paths into TDC stage-1 D pins, through the FDLY chain to `uo_out[6]`, and
  through the RO loop.

---

## 10. Toolchain contract

### 10.1 Assembly syntax (vasm)

```
.program uart_tx          ; one program per file section
.side_set 1 opt           ; [count] [opt] [pindirs]
.origin 0                 ; optional fixed load address
.wrap_target
    pull block      side 1
    set x, 7        side 0 [7]
bitloop:
    out pins, 1
    jmp x--, bitloop       [6]
.wrap
.lane 0 clkdiv=27.125 out_base=0 out_count=1 side_base=0 jmp_pin=8 out_shr=1
.define BAUD 115200
```

Mnemonics follow §5 (`jmp`, `wait`, `in`, `out`, `push`, `pull`, `mov`, `evt`, `set`,
`add`/`sub`). Delay `[n]`, side-set `side v`. Errors: `file:line: message` for IMEM
overflow, delay/side-set out of range, unknown symbol, illegal operand, clock
divider out of range. The EVT clear form is written `evt clr`. The assembler also
accepts `nop`, `.word`, `.tdc`, `.fdly`, `.ro`, `wait time` (no polarity) and the
MOV operators `!`/`~` (invert) and `::` (bit reverse); `docs/isa.md` is the complete
reference of the accepted syntax.

### 10.2 Image (JSON)

```json
{ "imem": [{"addr": 0, "word": 12345}],
  "regs": [{"addr": 16, "value": 1}],
  "init": [{"lane": 0, "word": 51200}],
  "enable_mask": 1 }
```

Loader order: CTRL.EN←0, write IMEM, write regs, run `init` entries as forced
instructions (INSTR_HI, INSTR_LO of that lane; used for idle pin levels), RESTART the
lanes in enable_mask, CTRL.EN←mask. Assembler: `.init <instruction>` inside a program.
Each statement and `.lane` option uses the `.define` values in effect at its line.

### 10.3 Transport

`class Transport: async xfer(tx: bytes) -> bytes` (full-duplex, one CS_N assertion).
`vernier.Device(transport)` provides `write_imem`, `write_reg`,
`read_reg`, `txf_write`, `rxf_read`, `tdc_snapshot`, `load(image)`.
Implementations: `CocotbTransport` (bit-bangs ui_in[7:5], samples uo_out[7]),
`SerialTransport` (Tiny Tapeout demo board running
`tools/vernier/board/vernier_host.py`).

---

## 11. Change log

- v1.1: INSTR split into INSTR_HI (+8) / INSTR_LO (+9, trigger); X/Y moved to +A/+B.
  Forced-instruction cycle suppresses normal execution. TDC OWNER restricts popping;
  FREEZE suppresses events; TDCC definition made exact. FDLY write priority.
- v1.2: RXF_READ pops at the first SCK rising edge of a word (was: at load, which
  lost a word at the end of every read). RESTART suppresses execution in its cycle.
  READ_IMEM start address is also taken mod IMEM_DEPTH.
- v1.6 RTL fix (no spec change), found by the formal `lane` job: a PC write now clears
  the EVT set-wait hidden bit (§12), and every executed illegal instruction sets
  FLAGS.HALT (§5.8); the RTL had deviated in both.
- v1.6 RTL timing change (no spec change): the WAIT pin condition indexes the pins
  directly (`pins_in[(IN_BASE + idx) mod 16]`) instead of rotating the IN window
  first; same function, shorter path.
- v1.6: lane instruction prefetch register (timing: the IMEM read mux and the
  execute logic are now in different cycles). No architectural change except §12
  IMEM write visibility.
- v1.5: IMEM_DEPTH 64 → 32 and READ_IMEM (0x02) removed. The 5-port 64-word IMEM
  was ~1/3 of the chip's routing demand and made detailed routing fail. 0x02 is now an
  unknown command. PC, START, JMP/OUT/MOV PC targets are 5 bits.
- v1.4: TDC suppresses events for 7 clk after EN rises. §6.3 calibration notes
  corrected (one transition per clk/2 snapshot), EVCOUNT includes glitches.
- v1.3: §12 added (clarifications confirmed against RTL by the lockstep ISS).

---

## 12. Clarifications (binding; confirmed by RTL ↔ ISS lockstep unless marked *ISS only*)

Timing
- Each lane prefetches IMEM[next PC] into an instruction register every cycle, so an
  IMEM word written by the host is seen by a lane from one cycle after the write
  commits. Load programs with the lanes disabled (the loader does).
- Host register/IMEM write latency: the write commits at the 3rd clock edge after the
  edge that samples SCK=1 on the last bit of the word (K = 3).
- Lane inputs: a pin change before edge *k* is used by an instruction executing at
  edge *k+2*. Pin outputs are combinational from `pin_out` (no extra output register).
- TB_RST at edge *e*: an instruction at *e+1* reads TB = 0.
- Forced instruction committed at edge *e* has its effects at edge *e+1*.

Lane
- PC.stalled (bit 8): set by a stalled attempt; cleared on completion and RESTART;
  delay ticks and forced instructions do not change it.
- OUT PINDIRS writes the same min(n, OUT_COUNT) pins as OUT PINS.
- WAIT evt pol=1 auto-clear is a "clear" in the §5.7 ordering.
- `EVT set wait` keeps one hidden state bit (set already done); cleared on completion,
  RESTART, or a PC write.
- CLKDIV_INT = 0 with FRAC ≠ 0: DIV = 65536·256 + FRAC. *ISS only*
- RESTART clears `halted` but not FLAGS.HALT (W1C). An illegal instruction applies no
  side-set and leaves the PC unchanged.
- A forced instruction that would stall gets no side-set and no effects (so a forced
  `EVT set wait` does nothing). *ISS only*
- A lane write to FDLY changes only TAP; FDLY.EN is host-only.
- IMEM reset value: all words 0 (`jmp 0`).

FIFOs, flags, TDC
- FIFO full/empty are judged at the start of the cycle: a host TXF push into a full
  FIFO is dropped even if the lane pops in that cycle; a host RXF read of an empty FIFO
  returns 0 even if the lane pushes in that cycle.
- FLAGS W1C in the same cycle as a hardware set: the clear wins for that cycle only if
  no new event occurs; a new event in that cycle sets the flag again.
- TDC pop clears only `valid`; TDCC/fine bits keep their values but the TDCF read
  returns 0 while not valid. An event arriving in the same cycle as a pop is accepted.

Assembler
- `.side_set N opt` → SIDE_COUNT = N + 1 (the enable bit is included).
- Without `opt`, side-set is mandatory on every instruction of the program.
