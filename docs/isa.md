# Vernier — Programming guide

This guide explains how to write programs for the Vernier protocol lanes, how
to assemble and load them, and which timing rules a program has to respect.

- Normative behaviour: `docs/spec.md` (v1.6), mainly §4, §5, §10 and §12.
  Section numbers below (§n) refer to the spec.
- Assembler: `tools/vasm.py`. Where the spec's notation and the assembler
  differ, this guide shows what the assembler accepts.
- Existing programs, their word formats and measured limits: `docs/programs.md`.
- TDC circuit, calibration and accuracy: `docs/tdc.md`.

Contents: 1 lane model · 2 assembler · 3 instruction reference · 4 host-side
flow · 5 tutorial: WS2812 · 6 worked example: SPI target with a TDC wait
source · 7 timing rules · 8 pitfalls.

---

## 1. The lane model

Vernier has four lanes. They share one instruction memory (IMEM) of
32 × 20-bit words; each lane runs its own program counter over its own part of
IMEM. A lane is a small in-order machine similar to an RP2040 PIO state machine.

```mermaid
flowchart LR
    HOST["host SPI port"] -- "TXF_WRITE" --> TXF["TX FIFO<br/>4 × 16"]
    TXF -- "pull / autopull" --> OSR["OSR + osr_cnt"]
    OSR -- "out" --> DST["pins, pindirs, X, Y,<br/>PC, ISR, FDLY"]
    PIN["pins P0–P15<br/>(2-FF synchroniser)"] -- "in pins" --> ISR["ISR + isr_cnt"]
    PIN -- "wait, jmp pin, mov pins" --> EX
    ISR -- "push / autopush" --> RXF["RX FIFO<br/>4 × 16"]
    RXF -- "RXF_READ" --> HOST
    IMEM["IMEM 32 × 20<br/>(shared)"] --> IR["prefetch<br/>register"] --> EX["execute<br/>PC, X, Y, delay"]
    DIV["clock divider<br/>INT + FRAC/256"] -- "tick" --> EX
    EX -- "side-set, set, out, mov" --> POUT["pin_out / pin_dir<br/>(per lane)"]
    POUT --> OWN["owner mux<br/>(OWNER_LO/HI)"] --> PADS["uo_out, uio_out, uio_oe"]
    EX -- "evt set/clr, wait evt" --- EVT["EVT[7:0]<br/>(shared)"]
    TDC["TDC ch0 / ch1<br/>pending event"] -- "wait tdc, mov tdcc/tdcf" --> EX
    TB["TB[15:0]<br/>(shared)"] -- "in tb, mov tb, wait time" --> EX
```

Per-lane state (§4.1):

| State | Size | Use |
|-------|------|-----|
| PC | 5 bits | Program counter (IMEM address 0–31) |
| X, Y | 16 bits each | Scratch, loop counters (`jmp x--`), compare (`jmp x!=y`), `wait time` deadline (X) |
| ISR, isr_cnt | 16 bits, 0–16 | Input shift register and its bit count |
| OSR, osr_cnt | 16 bits, 0–16 | Output shift register and the number of bits already shifted out (16 = empty) |
| delay counter | 5 bits | Extra ticks after an instruction |
| pin_out, pin_dir | 16 bits each | The lane's own copy of all 16 pin values and directions |
| TX FIFO, RX FIFO | 4 × 16 bits each | Host → lane and lane → host |
| halted | 1 bit | Set by an illegal instruction, cleared by RESTART |

Shared by all lanes: the event flags `EVT[7:0]`, the timebase `TB[15:0]`, the
fine-delay tap `FDLY.TAP`, and the pending event register of each TDC channel.

### 1.1 Clock divider and ticks

A lane executes on *ticks*. Every `clk`, while the lane is enabled,
`div_acc += 256`, and when `div_acc ≥ DIV` the lane ticks and `div_acc −= DIV`,
with `DIV = CLKDIV_INT·256 + CLKDIV_FRAC` (§4.2). So the tick rate is
`f_clk / (INT + FRAC/256)`. With `FRAC ≠ 0` the spacing between ticks
alternates between two whole numbers of `clk` cycles, so single edges jitter by
one `clk` while the average rate is exact.

In vasm, `.lane … clkdiv=<expr>` accepts any value from 1.0 to 65536.996. It is
rounded to 1/256, and vasm warns if the rounding error exceeds 1000 ppm.
Example: `clkdiv=SYSCLK/(115200*8)` = 54.2535 becomes INT 54, FRAC 65
(54.25391). A lane cannot tick faster than `clk` (50 MHz, 20 ns).

### 1.2 Execution and stalls

On each tick (§4.3):

1. If the delay counter is not 0, it is decremented and nothing else happens.
2. Otherwise the lane executes `IMEM[PC]`. If the instruction **stalls** (its
   wait condition is false, or it needs a FIFO that is full or empty), only its
   side-set is applied, and it is tried again on the next tick. Otherwise its
   effects happen, the delay counter is loaded from the delay field, and the PC
   advances.

So an instruction with delay `[d]` that does not stall takes exactly `1 + d`
ticks. There are no other hidden cycles: a jump costs the same as any other
instruction.

Next PC (§4.4): the written value if the instruction wrote the PC (taken `jmp`,
`out pc`, `mov pc`); otherwise `WRAP_BOTTOM` if `PC == WRAP_TOP`; otherwise
`PC + 1` (mod 32).

### 1.3 Side-set and delay

Bits [15:11] of every instruction are shared between side-set and delay
(§4.5). `.side_set N [opt] [pindirs]` reserves the top `S` bits for side-set,
where `S = N + 1` with `opt` (the extra bit is the enable) and `S = N`
without it. The low `5 − S` bits are the delay.

| Directive | S (`SIDE_COUNT`) | `side v` | Max delay `[d]` |
|-----------|------------------|----------|-----------------|
| none or `.side_set 0` | 0 | not allowed | 31 |
| `.side_set 1` | 1 | 0–1, required on every instruction | 15 |
| `.side_set 1 opt` | 2 | 0–1, optional | 7 |
| `.side_set 2` | 2 | 0–3, required | 7 |
| `.side_set 2 opt` | 3 | 0–3, optional | 3 |
| `.side_set 3` | 3 | 0–7, required | 3 |
| `.side_set 3 opt` / `.side_set 4` | 4 | 0–7 / 0–15 | 1 |
| `.side_set 4 opt` / `.side_set 5` | 5 | 0–15 / 0–31 | 0 |

- Side-set data bit *i* goes to `pin_out[(SIDE_BASE + i) mod 16]`, or to
  `pin_dir` with `pindirs`.
- Side-set is applied in the tick the instruction starts, **also when the
  instruction stalls**. Programs use this on purpose: a `wait` with a side-set
  releases a line and then waits for it (I2C clock stretching), and an `out`
  that stalls on an empty FIFO holds the line at its side-set level (WS2812
  latch).
- If the instruction itself and its side-set write the same pin in the same
  tick, the side-set wins.
- An illegal instruction applies no side-set.

### 1.4 Wrap

`.wrap_target` and `.wrap` set `WRAP_BOTTOM` and `WRAP_TOP` in `EXECCTRL`. After
the instruction at `.wrap` the lane continues at `.wrap_target` without a jump
instruction, so a loop body costs no extra word or tick. Defaults: the first and
the last instruction of the program. The start address after RESTART (`START`)
is the first instruction unless `.lane … start=<label>` says otherwise.

### 1.5 Pins, pin groups and ownership

| Pin | Lane input | Lane output |
|-----|------------|-------------|
| P0–P4 | `ui_in[0..4]` | `uo_out[0..4]` |
| P5, P6 | `ui_in[5..6]` (host CS_N, MOSI) | `uo_out[5..6]`; P6 optionally through FDLY |
| P7 | `ui_in[7]` (host SCK) | none: `uo_out[7]` is the host MISO |
| P8–P15 | `uio_in[0..7]` | `uio_out[0..7]`, output enable `uio_oe` = `pin_dir` |

Pin groups (all indices mod 16, §4.6):

| Group | Configured by | Used by |
|-------|---------------|---------|
| IN | `in_base` | `in pins`, `mov x, pins`, `wait <pol> pin <i>` (relative to `in_base`) |
| OUT | `out_base`, `out_count` | `out pins`, `out pindirs`, `mov pins` |
| SET | `set_base`, `set_count` | `set pins`, `set pindirs` |
| SIDE | `side_base`, `.side_set` | `side v` |
| absolute | `jmp_pin`; the index in `wait <pol> gpio <i>` | `jmp pin`, `wait gpio` |

Ownership (§1.1): every output pin has exactly one owner lane, set in
`OWNER_LO` / `OWNER_HI`. Only the owner's `pin_out` and `pin_dir` reach the
pin; other lanes may write their own copies without effect. vasm sets the
owners from `.lane … owns=<pins>`. A pin that no `owns=` lists is owned by
lane 0.

Direction: on P0–P6, `pin_dir` has no effect (they are always outputs). On
P8–P15, `pin_dir = 1` enables the output driver, so a lane must set it before
the pin drives anything. Open-drain lines (I2C, 1-Wire) keep `pin_out = 0` and
toggle `pin_dir`: 1 pulls low, 0 releases. Such a program can never drive the
line high.

All lane inputs pass a 2-flop synchroniser (§7). TDC inputs do not.

### 1.6 FIFOs, shift direction, autopush and autopull

The host pushes 16-bit words into a lane's TX FIFO (`TXF_WRITE`) and pops its
RX FIFO (`RXF_READ`). `FSTAT` shows not-empty/full per lane; `FLAGS.TXOVF` and
`FLAGS.RXUNF` record a push into a full TX FIFO and a pop from an empty RX FIFO.

Where bits go depends on the shift direction (`in_shr`, `out_shr`; 0 = left):

| Operation | Left (default) | Right (`*_shr=1`) |
|-----------|----------------|-------------------|
| `out <dst>, n` | takes `OSR[15:16−n]`: the host puts the first bit in bit 15 (`spi_master`: byte << 8) | takes `OSR[n−1:0]`: first bit in bit 0 (`uart_tx`: byte in [7:0]) |
| `in <src>, n` | `ISR = ISR << n \| d`: after 8 one-bit shifts the byte is in [7:0] | `ISR = ISR >> n \| d << (16−n)`: after 8 one-bit shifts the byte is in [15:8] (`uart_rx`) |

- **Autopull** (`autopull=1`, threshold `pull_thr`, §5.4): before an `out`, if
  `osr_cnt ≥ pull_thr`, the lane pops the TX FIFO into OSR and continues in the
  same tick, or stalls if the FIFO is empty. After reset or RESTART,
  `osr_cnt = 16`, so the first `out` pulls.
- **Autopush** (`autopush=1`, threshold `push_thr`, §5.3): after an `in`, if
  `isr_cnt ≥ push_thr`, ISR is pushed and cleared, or the `in` stalls if the RX
  FIFO is full.
- Thresholds in vasm are 1–16 (default 16). They need not divide 16: `ws2812`
  pulls every 12 bits, `i2c_master` every 13, `onewire_master` every 15.

### 1.7 Events

`EVT[7:0]` are eight flags shared by the lanes and the host (register 0x06).
`evt set k`, `evt clr k`, `evt set k wait` (set, then stall until another lane
or the host clears it), and `wait 1 evt k` (wait for the flag, then clear it)
let lanes synchronise without the host. In one cycle all clears apply first,
then all sets (a set wins), then a host write to `EVT` replaces the result
(§5.7, §12).

### 1.8 TDC access

Each TDC channel *c* has a one-deep pending event (§6.2): a coarse time
`TDCCc` (the value of `TB` immediately after the clock edge at which the
delay line captured the edge) and a fine word
`TDCFc` = {[15] valid, [14] pol, [13] glitch, [12] nofine, [11:9] 0, [8:0] fine}.

| Access | Effect |
|--------|--------|
| `wait 1 tdc c` | stall until channel *c* has a valid event |
| `mov <dst>, tdccc` | read the coarse time (no pop) |
| `mov <dst>, tdcfc` | read the fine word; **pops** the event if this lane is the channel's `OWNER`, otherwise only reads |

The fine word reads 0 while no event is pending (§12), so `mov y, tdcf0`
followed by `jmp !y, …` is a non-blocking "has an event arrived?" test. A new
event while one is pending is dropped and sets `FLAGS.TDCc_OVR`. The channel is
configured with `.tdc` (§2.5); `docs/tdc.md` explains the meaning of `fine`.

### 1.9 Timebase

`TB` counts `clk` cycles (16 bits, wraps). `in tb, n` and `mov x, tb` read it;
`wait time` stalls until `(TB − X) mod 2^16 < 2^15`, that is until TB has
reached the value in X. An instruction that reads TB in cycle *n* sees the
value at the start of that cycle (§1.2).

---

## 2. The assembler (`tools/vasm.py`)

### 2.1 Command line

```sh
python tools/vasm.py programs/uart_tx.vasm -o uart_tx.json          # image JSON
python tools/vasm.py programs/uart_tx.vasm --listing                 # listing only
python tools/vasm.py programs/uart_tx.vasm -D BAUD=9600 -o uart.json # override a .define
python tools/vasm.py programs/uart_tx.vasm programs/uart_rx.vasm -o uart2.json  # several programs, one image
python tools/vasm.py programs/uart_tx.vasm --sysclk 25e6 -o slow.json           # other project clock
```

- Without `-o` and without `--listing` the JSON image goes to stdout. With
  `--listing` and `-o`, the listing goes to stdout and the image to the file.
- `-D NAME=VALUE` (repeatable) overrides the `.define NAME` of the source: the
  source line is skipped. The value is an expression without names.
- `--sysclk` sets the predefined name `SYSCLK` (default `50e6`).
- Errors are printed as `file:line: error: message` and the exit code is 1.

The listing shows address, hex word and source:

```text
; program uart_tx @ 0
 0: 4fd00    pull block          side 1 [7]
 1: 7b907    set x, 7            side 0 [7]
 2: 30001    out pins, 1
 3: 03202    jmp x--, bitloop           [6]
init lane 0: 5c202    nop side 1
```

### 2.2 Source format

- One statement per line. Comments start with `;` or `//`.
- Labels: `name:` alone on a line or in front of an instruction. Labels are
  local to their `.program`. A jump target is a label or an absolute IMEM
  address (0–31).
- Numbers and expressions use Python syntax: `12`, `0x1F`, `1e6`, operators
  `+ - * / // % << >> | & ^`, unary `- + ~`, parentheses, and names from
  `.define`. Integer fields reject non-integer results; `clkdiv` accepts real
  values. Example: `clkdiv=SYSCLK/(BAUD*8)`.
- `.define NAME expr` is global (it may appear anywhere, also between
  programs). Every statement is evaluated with the values in effect at its own
  line, so several files that each define `LANE` can be assembled together.
- Mnemonics and operand keywords are case-insensitive; label and define names
  are case-sensitive.

### 2.3 Directives

| Directive | Meaning |
|-----------|---------|
| `.program <name>` | Start a program. Required before any instruction. |
| `.define <NAME> <expr>` | Named constant (§2.2). |
| `.side_set <N> [opt] [pindirs]` | Side-set width and mode (§1.3). `N` 0–5; `N + opt` ≤ 5. Without `opt` every instruction must have `side v`. |
| `.origin <addr>` | Fixed load address of the program (0–31). Default: right after the previous program. |
| `.wrap_target` / `.wrap` | Loop bounds (§1.4): `.wrap_target` before the first instruction of the loop, `.wrap` after its last. |
| `.lane <n> key=value …` | Run this program on lane *n* with the given configuration (§2.4). Several `.lane` lines may run one program on several lanes. |
| `.init <instruction>` | Instruction executed once as a forced instruction on every lane of this program, after the registers are written and before the lane starts (§4). Used for idle pin levels. |
| `.tdc <c> key=value …` | Configure TDC channel *c* (§2.5). |
| `.fdly en=<0/1> tap=<0–383>` | Configure the fine-delay output on `uo_out[6]` (`en` default 1, `tap` default 0). |
| `.ro en=<0/1>` | Ring oscillator enable (default 1). |
| `.word <expr>` | Emit a raw 20-bit word (no checks; can encode illegal instructions). |

### 2.4 `.lane` options

| Option | Register field | Range | Default |
|--------|----------------|-------|---------|
| `clkdiv` | `CLKDIV_INT`, `CLKDIV_FRAC` | 1.0–65536.996 | 1 |
| `in_base` | `PINCTRL1.IN_BASE` | 0–15 | 0 |
| `out_base`, `out_count` | `PINCTRL0.OUT_BASE`, `OUT_COUNT` | 0–15, 0–16 | 0, **0** |
| `set_base`, `set_count` | `PINCTRL0.SET_BASE`, `SET_COUNT` | 0–15, 0–5 | 0, **0** |
| `side_base` | `PINCTRL1.SIDE_BASE` | 0–15 | required if the program uses side-set |
| `jmp_pin` | `EXECCTRL.JMP_PIN` | 0–15 | 0 |
| `autopush`, `push_thr` | `SHIFTCTRL` | 0/1, 1–16 | 0, 16 |
| `autopull`, `pull_thr` | `SHIFTCTRL` | 0/1, 1–16 | 0, 16 |
| `in_shr`, `out_shr` | `SHIFTCTRL.IN_SHR`, `OUT_SHR` | 0/1 | 0 (shift left) |
| `start` | `START` | label (or absolute address) | first instruction |
| `owns` | `OWNER_LO/HI` | list of pins and ranges, e.g. `owns=1,2,3` or `owns=8-11` | none |
| `enable` | bit *n* of `enable_mask` | 0/1 | 1 |

Set automatically from the program: `WRAP_BOTTOM`/`WRAP_TOP`,
`SIDE_COUNT`, `SIDE_EN` (`opt`) and `SIDE_PINDIR` (`pindirs`). vasm rejects a
second `.lane` for the same lane, a pin owned by two lanes, and `owns=7`.

### 2.5 `.tdc` options

| Option | Field | Range | Default |
|--------|-------|-------|---------|
| `src` | `TCTRL.SRC` | 0–15: 0–4 `ui_in[0..4]`, 5 clk/2, 6 ring osc., 7 zero, 8–15 `uio_in[0..7]` (for P0–P4 and P8–P15 the SRC number equals the pin number) | 7 |
| `owner` | `TCTRL.OWNER` | 0–3 | 0 |
| `en`, `freeze` | `TCTRL.EN`, `FREEZE` | 0/1 | 1, 0 |
| `rise`, `fall`, `glitch` | `RISE_EN`, `FALL_EN`, `GLITCH_EN` | 0/1 | 1, 1, 1 |
| `window` | `WINDOW` | 1–383 | 383 |

### 2.6 Layout and several programs

Programs are placed one after another from address 0 in source order, unless
`.origin` fixes an address. vasm reports an IMEM overflow (with the number of
missing words) and overlapping programs. When several files are given, they
are parsed in order into one image; each file's `.define` values apply to its
own lines. A `-D` value, however, replaces that name in every file.

---

## 3. Instruction reference

```text
 19   16 15        11 10                                   0
+-------+------------+--------------------------------------+
|  op   | side/delay |               args                    |
+-------+------------+--------------------------------------+
```

Every instruction may end with `side <v>` and/or `[<d>]` (in either order),
for example `out pins, 1 side 0 [3]`. Reserved argument bits are 0. A bit count
`n` is written 1–16 (16 is encoded as 0). Any encoding listed as illegal, and
op 9–15, halts the lane (§5.8): `halted` and `FLAGS.HALT[n]` are set, nothing
else changes, RESTART resumes.

### op 0 — JMP (never stalls)

Args: `[10:8] cond`, `[4:0] addr`.

| Form | cond | Jumps when |
|------|------|------------|
| `jmp <target>` | 0 | always |
| `jmp !x, <target>` | 1 | X == 0 |
| `jmp x--, <target>` | 2 | X != 0 before the decrement; X is decremented in both cases |
| `jmp !y, <target>` | 3 | Y == 0 |
| `jmp y--, <target>` | 4 | Y != 0 before the decrement; Y always decremented |
| `jmp x!=y, <target>` | 5 | X != Y |
| `jmp pin, <target>` | 6 | input P[`jmp_pin`] == 1 |
| `jmp !osre, <target>` | 7 | `osr_cnt < pull_thr` (OSR not yet empty) |

The comma between condition and target is required.

### op 1 — WAIT (stalls until the condition holds)

Args: `[10] pol`, `[9:7] src`, `[3:0] idx`. Operands are separated by spaces,
not commas.

| Form | src | Condition |
|------|-----|-----------|
| `wait <0/1> gpio <0–15>` | 0 | P[idx] == pol (absolute pin) |
| `wait <0/1> pin <0–15>` | 1 | P[(in_base + idx) mod 16] == pol |
| `wait <0/1> evt <0–7>` | 2 | EVT[idx] == pol; with pol = 1 the flag is cleared when the wait completes |
| `wait <0/1> tdc <0–1>` | 3 | `valid` of TDC channel idx == pol |
| `wait time` | 4 | (TB − X) mod 2^16 < 2^15 (TB has reached X) |

src 5–7 are illegal.

### op 2 — IN

Args: `[10:8] src`, `[4:0] n`. Form: `in <src>, <1–16>`.

| src | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|-----|---|---|---|---|---|---|---|---|
| Keyword | `pins` | `x` | `y` | `null` (zeros) | `tb` | illegal | `isr` | `osr` |

Shifts the low `n` bits of the source into ISR (direction: §1.6),
`isr_cnt = min(16, isr_cnt + n)`. **Stalls** only with autopush when the new
`isr_cnt ≥ push_thr` and the RX FIFO is full (then nothing changes).

### op 3 — OUT

Args: `[10:8] dst`, `[4:0] n`. Form: `out <dst>, <1–16>`.

| dst | Effect of the `n` bits `d` |
|-----|----------------------------|
| 0 `pins` | OUT pins ← d (at most min(n, `out_count`) pins) |
| 1 `x`, 2 `y` | ← d, zero-extended |
| 3 `null` | discarded |
| 4 `pindirs` | `pin_dir` of the OUT pins ← d |
| 5 `pc` | PC ← d[4:0] |
| 6 `isr` | ISR ← d, `isr_cnt` ← n |
| 7 `fdly` | global `FDLY.TAP` ← d[8:0] |

`osr_cnt = min(16, osr_cnt + n)`. **Stalls** only with autopull when
`osr_cnt ≥ pull_thr` and the TX FIFO is empty (side-set still applies).

### op 4 — PUSH / PULL

Args: `[10]` 0 = push, 1 = pull; `[9]` iffull / ifempty; `[8]` block.

| Form | Effect |
|------|--------|
| `push [iffull] [block\|noblock]` | If `iffull` and `isr_cnt < push_thr`: no-op. If the RX FIFO is full: `block` stalls, `noblock` drops the word. Otherwise RX ← ISR. Then ISR ← 0, `isr_cnt` ← 0. |
| `pull [ifempty] [block\|noblock]` | If `ifempty` and `osr_cnt < pull_thr`: no-op. If the TX FIFO is empty: `block` stalls, `noblock` copies X into OSR. Otherwise OSR ← pop. Then `osr_cnt` ← 0. |

`block` is the default. Note that `push noblock` on a full FIFO still clears
ISR.

### op 5 — MOV (never stalls)

Args: `[10:8] dst`, `[7:6] op`, `[4:0] src`. Form:
`mov <dst>, <src>`, `mov <dst>, !<src>` or `~<src>` (invert, op 1),
`mov <dst>, ::<src>` (16-bit bit reverse, op 2). op 3 is illegal.

| src | Value |
|-----|-------|
| 0 `pins` | IN pins (16 bits) |
| 1 `x`, 2 `y` | X, Y |
| 3 `null` | 0 |
| 4 `status` | [0] TX FIFO not empty, [1] RX FIFO not full, other bits 0 |
| 5 `isr`, 6 `osr` | ISR, OSR |
| 7 `tb` | timebase |
| 8 `tdcc0`, 10 `tdcc1` | coarse time of the pending TDC event |
| 9 `tdcf0`, 11 `tdcf1` | fine word of the pending TDC event; pops it if this lane owns the channel |
| 12 `evts` | {8'b0, EVT[7:0]} |
| 13–31 | illegal |

| dst | Effect |
|-----|--------|
| 0 `pins` | OUT pins ← v |
| 1 `x`, 2 `y` | ← v |
| 3 `fdly` | `FDLY.TAP` ← v[8:0] |
| 4 `pc` | PC ← v[4:0] |
| 5 `isr` | ISR ← v, `isr_cnt` ← 0 |
| 6 `osr` | OSR ← v, `osr_cnt` ← 0 |
| 7 | illegal |

`nop` assembles as `mov y, y`.

### op 6 — EVT

Args: `[10]` 0 = set, 1 = clear; `[9] wait`; `[2:0] idx`.

| Form | Effect |
|------|--------|
| `evt set <0–7>` | EVT[idx] ← 1 |
| `evt set <0–7> wait` | EVT[idx] ← 1 once, then **stall** until EVT[idx] == 0 |
| `evt clr <0–7>` | EVT[idx] ← 0 |

The spec calls the clear form "clear"; the assembler keyword is `clr`.

### op 7 — SET (never stalls)

Args: `[10:8] dst`, `[4:0] imm`. Form: `set <dst>, <0–31>`.

| dst | 0 `pins` | 1 `x` | 2 `y` | 4 `pindirs` | 3, 5–7 |
|-----|----------|-------|-------|-------------|--------|
| Effect | SET pins ← imm | X ← imm | Y ← imm | `pin_dir` of SET pins ← imm | illegal |

### op 8 — ALU (never stalls)

Args: `[10:8] fn`, `[4:0] imm`; all results mod 2^16.

| Form | fn | Effect |
|------|----|--------|
| `add x, y` | 0 | X ← X + Y |
| `sub x, y` | 1 | X ← X − Y |
| `add x, <0–31>` / `sub x, <0–31>` | 2 / 3 | X ← X ± imm |
| `add y, <0–31>` / `sub y, <0–31>` | 4 / 5 | Y ← Y ± imm |

fn 6–7 are illegal.

---

## 4. Host-side flow

### 4.1 Image and loader

vasm produces a JSON image (§10.2):

```json
{"imem": [{"addr": 0, "word": 326912}, ...],
 "regs": [{"addr": 16, "value": 54}, ...],
 "enable_mask": 1,
 "init": [{"lane": 0, "word": 377346}]}
```

`regs` contains the lane registers of every `.lane`, `OWNER_LO`/`OWNER_HI`,
and the `.tdc`/`.fdly`/`.ro` registers, in that order. `init` appears only if
a program has `.init`. The loader `vernier.Device.load(image)`
(`tools/vernier/device.py`) accepts an image dict, a JSON string or a path,
validates it (`tools/vernier/image.py`: addresses, word widths, no `CTRL`, no
read-only registers) and then does, over the host SPI port:

1. `CTRL ← 0` (all lanes disabled);
2. `WRITE_IMEM` for each run of consecutive addresses;
3. `WRITE_REG` for each run of consecutive registers;
4. for each `init` entry, one write of `INSTR_HI`, `INSTR_LO` of that lane
   (the write to `INSTR_LO` runs the forced instruction);
5. `CTRL.RESTART` for the lanes in `enable_mask`;
6. `CTRL.EN ← enable_mask`.

The sequence can be inspected without hardware with `RecordingTransport`
(run from the repository root):

```python
import asyncio, sys
sys.path.insert(0, "tools")
import vasm
from vernier import Device, RecordingTransport

img = vasm.image_dict(vasm.assemble_file("programs/uart_tx.vasm", 50e6, {"BAUD": 9600}))
t = RecordingTransport()
asyncio.run(Device(t).load(img))
for tx in t.transactions:
    print(tx.hex(" "))
```

```text
03 01 00 00                                       WRITE_REG CTRL = 0
01 00 04 fd 00 07 b9 07 03 00 01 00 32 02         WRITE_IMEM @0, 4 words
03 10 02 8b 00 0b 00 03 61 08 00 10 02 00 00 00   WRITE_REG lane 0 regs 0x10..0x16
03 04 00 00 00 00                                 WRITE_REG OWNER_LO, OWNER_HI
03 18 00 05 c2 02                                 WRITE_REG INSTR_HI, INSTR_LO (.init)
03 01 00 10                                       WRITE_REG CTRL = RESTART lane 0
03 01 00 01                                       WRITE_REG CTRL = EN lane 0
```

Other `Device` methods: `write_imem`, `write_reg`, `read_reg`, `read1`,
`txf_write(lane, words)`, `rxf_read(lane, n)`, `tdc_snapshot(ch)`.

### 4.2 In simulation (cocotb)

`tools/vernier/sim.py` provides `setup(dut)`, which starts the 50 MHz clock,
resets the design and returns `(Device, CocotbTransport, MisoChecker)`. The
`CocotbTransport` bit-bangs `ui_in[7:5]` and samples `uo_out[7]`, so a test
drives the chip only through its pins. The protocol tests use the wrappers in
`test/proto_common.py` (`bringup`, `assemble`):

```python
import vasm                       # tools/ must be on sys.path
from vernier.sim import setup

d, t, chk = await setup(dut)      # inside a cocotb test
await d.load(vasm.image_dict(vasm.assemble_file("programs/uart_tx.vasm", 50e6, {"BAUD": 115200})))
await d.txf_write(0, [0x48, 0x69])          # "Hi" on uo_out[0]
```

Run one test module with, for example,
`cd test && make COCOTB_TEST_MODULES=test_proto_ws2812 SIM_BUILD=sim_build/ws`.

### 4.3 On the Tiny Tapeout demo board

The RP2350 on the demo board runs `tools/vernier/board/vernier_host.py`
(MicroPython). It bit-bangs the host SPI pins and serves a line protocol on USB
serial; the PC side is `vernier.SerialTransport` (needs `pyserial`).

```sh
mpremote cp tools/vernier/board/vernier_host.py :
# on the board: import vernier_host; vernier_host.main()
python tools/vernier_cli.py --port /dev/ttyACM0 clock 50e6
python tools/vernier_cli.py --port /dev/ttyACM0 reset
python tools/vernier_cli.py --port /dev/ttyACM0 read 0x00          # -> 0x00: 0x5601
python tools/vernier_cli.py --port /dev/ttyACM0 load programs/uart_tx.vasm -D BAUD=9600
python tools/vernier_cli.py --port /dev/ttyACM0 txf 0 0x48 0x69
python tools/vernier_cli.py --port /dev/ttyACM0 rxf 1 4
```

- `load` takes one `.vasm` file (assembled with the top-level `--sysclk`,
  default 50 MHz, which must match the `clock` setting) or an image `.json`.
  For several programs in one image, assemble them with `vasm.py` to JSON
  first.
- The CLI's `-D` values are evaluated like `vasm.py -D` (numbers or expressions).
- `vernier_host.py` has been tested against the RTL in
  `test/test_host_board.py` and with a pipe in `tools/tests/test_board.py`,
  but not on a board: its SDK calls follow the TT MicroPython SDK v3 README.

---

## 5. Tutorial: writing a new protocol (WS2812)

This section builds `programs/ws2812.vasm`, a driver for WS2812B LED chains,
from the datasheet.

### 5.1 The protocol

A WS2812B receives 24 bits per LED (G, R, B, MSB first) on one wire. Every bit
starts with a rising edge; the length of the high time codes the bit. A low
time longer than RES latches the colours. Timing from the Worldsemi WS2812B
datasheet (the same windows are in the test model `test/models/ws2812.py`):

| Symbol | Nominal | Tolerance | Model window |
|--------|---------|-----------|--------------|
| T0H (0: high) | 0.40 µs | ±150 ns | 250–550 ns |
| T1H (1: high) | 0.80 µs | ±150 ns | 650–950 ns |
| T0L (0: low) | 0.85 µs | ±150 ns | 700–1000 ns |
| T1L (1: low) | 0.45 µs | ±150 ns | 300–600 ns |
| RES (latch) | > 50 µs | | ≥ 50 µs |

### 5.2 Split each bit into three phases

Both bit values have the same shape: high for a while, optionally high for
longer, then low. Start each bit at the low phase that precedes its rising
edge (that is where the next bit has to be fetched):

```text
           T3 ticks             T1 ticks            T2 ticks
bit = 1  _________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\____
bit = 0  _________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_____________________/
         out x, 1  side 0  jmp !x  side 1       1: jmp bitloop side 1
         (fetch next bit)  (branch on the bit)  0: nop         side 0
```

So `T0H = T1`, `T1H = T1 + T2`, `T0L = T2 + T3` (the 0's low phase continues
into the next bit's first phase), and `T1L = T3`. Each phase is one
instruction whose side-set drives the pin and whose delay field sets its
length exactly: an instruction with `[d]` lasts `1 + d` ticks (§1.2). The
branch for the 1 and the 0 each take one instruction, so the whole bit loop is
four instructions and needs no counter.

### 5.3 Choose the tick and the constants

Three unknowns (T1, T2, T3) and four windows. With a 40 ns tick (`clkdiv=2`):

| Symbol | Formula | Ticks | Time | Datasheet |
|--------|---------|-------|------|-----------|
| T0H | T1 | 10 | 400 ns | 400 ± 150 |
| T1H | T1 + T2 | 20 | 800 ns | 800 ± 150 |
| T0L | T2 + T3 | 21 | 840 ns | 850 ± 150 |
| T1L | T3 | 11 | 440 ns | 450 ± 150 |
| bit | T1 + T2 + T3 | 31 | 1.24 µs (806 kbit/s) | 1.25 ± 0.6 µs |

The delay field limits the choice. The program needs one side-set bit, and it
is used on every instruction, so `.side_set 1` without `opt` leaves 4 delay bits
(max `[15]`, 16 ticks per instruction). `opt` would cost a delay bit (max
`[7]`), and vasm rejects `[10]`:

```text
error: delay 10 exceeds maximum 7 (3 delay bits left after 2 side-set bits)
```

A 20 ns tick (`clkdiv=1`) would need T3 = 22 ticks, a delay of 21, which also
does not fit:

```text
$ python tools/vasm.py programs/ws2812.vasm -D CLKDIV=1 -D T1=20 -D T2=20 -D T3=22
programs/ws2812.vasm:33: error: delay 21 exceeds maximum 15 (4 delay bits left after 1 side-set bits)
```

### 5.4 Feeding the data

`out x, 1` shifts one bit into X; `jmp !x` branches on it. With
`autopull=1 pull_thr=12` the `out` refills OSR from the TX FIFO every 12 bits,
inside the same tick, so the program has no `pull` and the bit timing does not
change at word boundaries. OSR shifts left (the default), so each host word
carries 12 bits in [15:4], first bit in bit 15, and one LED is exactly two
words:

```text
word 0 = (G << 4 | R >> 4) << 4        e.g. G,R,B = 0x12,0x34,0x56 -> 0x1230
word 1 = ((R & 15) << 8 | B) << 4                                    0x4560
```

The frame end needs no code either. When the host stops writing, the next
`out` stalls on the empty FIFO. The stalled `out` still applies its side-set
(§1.3), so DOUT stays low, and after RES the LEDs latch. When the host writes
the next frame, the lane continues at the start of a bit.

### 5.5 The program

```asm
; WS2812B driver, DOUT = P4 (uo_out[4]), lane 2, tick 40 ns
.define LANE 2
.define DOUT 4
.define CLKDIV 2
.define T1 10
.define T2 10
.define T3 11

.program ws2812
.side_set 1
.wrap_target
bitloop:
    out x, 1            side 0 [T3 - 1]  ; low phase, next bit (autopull)
    jmp !x, do_zero     side 1 [T1 - 1]  ; rising edge
    jmp bitloop         side 1 [T2 - 1]  ; 1: stays high
do_zero:
    nop                 side 0 [T2 - 1]  ; 0: low
.wrap
.lane LANE clkdiv=CLKDIV side_base=DOUT autopull=1 pull_thr=12 owns=DOUT
```

- `side_base=DOUT` and `owns=DOUT` connect the side-set bit to P4. P4 is on
  `uo_out`, so no `pin_dir` is needed (§1.5). No `out_count` is needed either:
  the data goes to X, not to pins.
- The line idles low after reset (`pin_out` = 0), so there is no `.init`.
- `.wrap` after `nop` returns to `bitloop` without a jump.

The WS2812B-V5 has different windows (T0H 220–380 ns; T1H, T0L, T1L
580–1000 ns; RES ≥ 280 µs). The same source covers it with
`-D T1=8 -D T2=8 -D T3=16`: 320 / 640 / 960 / 640 ns. T3 − 1 = 15 is the
largest delay that fits.

### 5.6 Host rate

The TX FIFO holds 4 words = 2 LEDs = about 60 µs of data, and the lane takes
one word every 12 bits (14.9 µs). The host has to keep the FIFO from running
empty while a frame is sent; an underrun inside a frame stretches a low phase
and corrupts the frame.

### 5.7 How it is verified

- `test/models/ws2812.py` is a receiver model written from the datasheets,
  not from the program. It measures every high and low time on the pin,
  decodes bits from the high time, checks every low time and bit period
  against the windows, latches a frame after a low ≥ RES, and records any
  violation or partial LED.
- `test/test_proto_ws2812.py` assembles the program, loads it through the host
  SPI port, and sends three frames (8, 5 and 12 LEDs, random colours) while
  keeping the TX FIFO topped up. It checks that every frame latches with the
  colours sent, that LEDs beyond a short frame keep their colour, that the
  model reports no error, that there are exactly two lows ≥ RES (between the
  frames), and that `FLAGS` stays clean. The same runs with the V5 timing. A
  third test pauses 20 µs inside a frame and checks that the model reports
  exactly that low time as an error and does not latch.
- Measured in the regression: T0H 400 ns, T1H 800 ns, lows 440–840 ns
  (WS2812B); T0H 320 ns, T1H 640 ns, lows 640–960 ns (V5).
- `test/iss_tests/test_programs_postfreeze.py::test_ws2812_bit_timing` runs
  the program in the golden ISS and checks every pulse to the exact `clk`
  count (`T1·2`, `(T1+T2)·2`, …) for both timings.

---

## 6. Worked example: SPI target with a TDC channel as a second wait source

A lane can wait for one condition at a time and has one `jmp_pin`. An SPI
target in mode 0 has to follow SCK, but CS_N can rise at any bit and end the
frame, so the lane would need to watch two pins at once.
`programs/spi_target.vasm` uses TDC channel 0 as an edge detector on CS_N: the
channel latches the CS_N rising edge as a pending event, whenever it happens,
and the lane checks for it in the loop where it polls SCK.

```asm
; SPI target, mode 0: SCK = P8, MOSI = P9, CS_N = P10 (inputs), MISO = P11
.define LANE 0
.define SCK 8
.define MOSI 9
.define CS 10
.define MISO 11

.program spi_target
.side_set 1 opt pindirs
sample:
    in pins, 1                  ; MOSI
    wait 0 gpio SCK             ; falling edge
    jmp !osre, bit              ; < 8 bits shifted out (pull_thr = 8)
    push noblock                ; received byte -> RX FIFO (dropped if full)
.wrap_target
byte:
    pull noblock        side 1  ; MISO byte (or X) -> OSR; drive MISO
bit:
    out pins, 1                 ; MISO = next bit
rise:
    jmp pin, sample             ; SCK high (jmp_pin = SCK)
    mov y, tdcf0                ; CS_N rose? (0 = no event; pops)
    jmp !y, rise
idle:
    wait 0 gpio CS      side 0  ; release MISO, wait for the next frame
.wrap
.lane LANE clkdiv=1 out_base=MISO out_count=1 side_base=MISO in_base=MOSI jmp_pin=SCK pull_thr=8 owns=MISO start=idle
.tdc 0 src=CS owner=LANE window=383 en=1 rise=1 fall=0 glitch=0
```

How it works:

- `.tdc 0 src=CS … rise=1 fall=0 glitch=0`: channel 0 watches `uio_in[2]`
  (SRC 10 = P10) and reports only rising edges. `owner=LANE` lets lane 0 pop
  the event.
- The SCK poll loop (`rise:`) is three instructions: `jmp pin` leaves when SCK
  is high; otherwise `mov y, tdcf0` reads the fine word, which is 0 while no
  event is pending and has bit 15 (valid) set when CS_N has risen. The read
  also pops the event. `jmp !y, rise` keeps polling while Y is 0; a non-zero Y
  falls through to `idle`.
- MISO (P11) is a `uio` pin, so it drives only while `pin_dir` = 1. The
  side-set is `pindirs`: `pull noblock side 1` enables the driver at the start
  of each byte, `wait 0 gpio CS side 0` releases it. Because the side-set
  applies while the `wait` stalls, MISO is released as soon as the lane
  reaches `idle`.
- `pull_thr=8` and no autopull: `jmp !osre` counts 8 bits per byte, and
  `pull noblock` loads the next TX word, or X (= 0, never written) when the
  FIFO is empty, so the lane never stalls on the host.
- After an abort, the partial TX byte is dropped (the next frame pulls a new
  word) and the partial RX bits stay in ISR[15:8] of the next pushed word; the
  host masks [7:0].

The cost is 10 instructions and one of the two TDC channels. Limits from the
program header and tests: SCK up to about 3.3 MHz (tested 2.5 and 3.125 MHz;
4.17 MHz fails, and `test_spi_target_too_fast` asserts the failure); CS_N high
time plus lead ≥ 200 ns, so that the CS_N event (TDC latency, §6.2) reaches
the poll loop before the next frame's first SCK rise. Details:
`docs/programs.md`.

---

## 7. Timing rules

All numbers are in `clk` cycles (20 ns at 50 MHz). Sources: §1, §2, §4,
§5.9, §6, §12.

| Rule | Consequence for programs |
|------|--------------------------|
| **Input latency.** Lane inputs pass a 2-flop synchroniser: a pin change before edge *k* is used by an instruction executing at edge *k + 2*. | A `wait`, `jmp pin` or `in pins` sees a change 2 clk late, plus up to one tick until the lane next executes. `uart_rx` accounts for this in its start-bit delay; `spi_master` needs `clkdiv ≥ 2` because MISO is sampled through the synchroniser. |
| **Outputs.** Pins are combinational from the owner's `pin_out` / `pin_dir`. | An output changes right after the clock edge at which the instruction (or its side-set) executes; there is no extra output register. |
| **TDC inputs are not synchronised.** Event latency from stage-1 capture to `valid` is L = 3 cycles. | A TDC event is visible to `wait tdc` / `mov tdcf` a few cycles after the edge. `tdc_pulse_measure` needs high time ≥ L + 3 clk and low time ≥ L + 5 clk so that each event is popped before the next arrives. No events for 7 clk after a channel is enabled. |
| **One tick per instruction**, plus `[d]` ticks of delay. A stall retries every tick. | Timing is exact and data-independent; a stalled instruction resumes up to one tick after its condition becomes true. |
| **Fractional divider.** Ticks follow the `div_acc` pattern. | With `FRAC ≠ 0`, individual ticks are 1 clk early or late; the average is exact. |
| **Forced instruction.** A write to `INSTR_LO` committed at edge *e* executes at edge *e + 1*, regardless of EN, divider, delay or halted. That cycle's normal tick is lost (the delay counter is not decremented); `div_acc` still advances. The delay field is ignored. A forced instruction that would stall does nothing (no side-set either; §12 marks this as confirmed in the ISS only). | `.init` uses this for idle levels. Do not use a forced instruction that can stall (for example `evt set k wait`, or a `pull block` on an empty FIFO). |
| **RESTART** takes effect at the edge of the `CTRL` write and suppresses execution in that cycle: PC ← START, ISR/OSR cleared (`osr_cnt` = 16), delay ← 0, `div_acc` ← 0, halted ← 0. X, Y, pins and FIFOs keep their values. | X and Y must be initialised by the program (or by `.init`) if their value matters. |
| **Host write latency.** A register or IMEM write commits at the 3rd clock edge after the edge that samples SCK = 1 on the last bit of the word. | Host actions are slow compared with lanes: at the 5 MHz SCK used in the tests, one FSTAT read plus a one-word write takes about 13 µs. |
| **IMEM prefetch.** Each lane prefetches `IMEM[next PC]` every cycle; a word written by the host is seen one cycle after the write commits. | Load programs with the lanes disabled (the loader does). |
| **TB.** An instruction reads TB as it was at the start of its cycle; after `TB_RST` at edge *e*, an instruction at *e + 1* reads 0. | `TDCC` uses the same TB, so lane timestamps and TDC coarse times are comparable. |
| **FIFO state is judged at the start of the cycle.** A host push into a full FIFO is dropped even if the lane pops in that cycle; a host pop of an empty FIFO returns 0 even if the lane pushes in that cycle. | Keep one word of margin when the host and the lane race. |
| **Events.** In one cycle: all clears, then all sets, then a host write. A `wait 1 evt k` auto-clear counts as a clear. | A set by one lane and a clear by another in the same cycle leaves the flag set. |
| **TDC pop.** A pop clears only `valid`; `TDCF` then reads 0. An event arriving in the same cycle as a pop is accepted. | Only one event can be pending: pop it before the next edge's event arrives, or it is dropped (`FLAGS.TDCc_OVR`). |
| **Host SPI port.** f_SCK ≤ f_clk / 10. | 5 MHz at 50 MHz. |

---

## 8. Common pitfalls

- **`jmp` needs a comma** between condition and target: `jmp x--, loop`. The
  spec's example in §10.1 (`jmp x-- bitloop`) does not assemble.
- **`wait` has no commas**: `wait 1 gpio 8`, `wait 0 pin 0`, `wait time`.
- **`out_count` and `set_count` default to 0.** With the defaults, `out pins`
  and `set pins` change no pin. Set them in `.lane`.
- **Driving a `uio` pin (P8–P15) needs `pin_dir = 1`** (for example
  `set pindirs, 1`, `.side_set … pindirs`, or an `.init`). P0–P6 always drive.
- **Ownership.** Only the owner lane drives a pin. A pin not listed in any
  `owns=` belongs to lane 0. P7 has no output.
- **`-D` applies to every file** on the command line. When combining programs
  that share a define name (`LANE`, `CLKDIV`, …), `-D` changes all of them;
  edit a copy instead. Example: `ws2812` and `spi_master` both use `CLKDIV`.
- **Numeric jump targets are absolute** IMEM addresses. Use labels, so that
  the program still works when it is placed after another program.
- **Default pins of different programs can clash.** vasm checks only output
  ownership, not inputs. Example: `i2c_master` defaults to SDA/SCL = P8/P9,
  and `spi_master` reads MISO on P9; `test/test_concurrency.py` moves I2C to
  P10/P11 with `SDA=10`.
- **`owns=` uses `-` as a range separator**: `owns=8-11` is P8–P11, and
  `owns=SCL-1` would be the empty range SCL..1; the assembler rejects it
  ("empty pin range"). Write `owns=SDA,SDA+1`.
- **Side-set without `opt` is required on every instruction**, including
  `.init` instructions (`.init set pins, 1 side 0`).
- **Side-set acts during stalls.** This is useful (§1.3), but a stalled
  instruction keeps its side-set level on the pin for as long as it stalls.
- **`mov isr, …` sets `isr_cnt` to 0**, `out isr, n` sets it to `n`. With
  autopush, a following `in` counts from there.
- **`pull noblock` on an empty FIFO copies X into OSR**, and
  `push noblock` on a full FIFO drops the word but still clears ISR.
- **Only the channel `OWNER` pops a TDC event.** On any other lane,
  `mov …, tdcfc` returns the word without popping, so `wait 1 tdc c` would stay
  true and the lane would read the same event again.
- **A forced instruction that would stall is discarded** (no effect; per
  §12 also no side-set, which is confirmed in the ISS only).
- **`clkdiv` below 1.0 is rejected**; non-representable values are rounded
  to 1/256 (warning above 1000 ppm).
- **An illegal encoding halts the lane silently** except for `FLAGS.HALT[n]`
  and `PC.halted`; check these when a lane stops. RESTART clears `halted`, not
  the flag.
