<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Vernier is a reprogrammable protocol emulator. No protocol is built into the
silicon: UART, SPI, I2C and others are small programs loaded over a host SPI
port after power-up. A new protocol only needs a new program.

**Protocol engine.** Four lanes share a 32 × 20-bit instruction memory. Each lane
is a small state machine in the style of the RP2040 PIO, with X/Y registers, input
and output shift registers, 4-word TX/RX FIFOs to the host, side-set, a delay field
and a fractional clock divider. Every instruction takes exactly one lane tick, so
timing is deterministic. Lanes can trigger each other through 8 shared event flags
without the host. Each output pin has an owner lane.

**Time-domain engine.** Two TDC channels sample any input on a 384-tap delay line
(hand-instantiated `buf_1` cells: 72–74 ps per tap at typical conditions, 48–118 ps
across process corners after layout), giving edge timestamps with a
resolution far below the 20 ns clock period. Lanes read the timestamps
(`wait 1 tdc 0`, `mov isr, tdcc0`, `mov isr, tdcf0`) and stream them to the host.
The host calibrates the delay line from two on-chip sources: a clk/2 toggle gives
taps per clock period, and a free-running ring oscillator gives a code-density
histogram for per-tap widths. A matching 384-tap fine-delay line on `uo_out[6]` can
shift an output edge by a programmable number of taps.

**Host port.** SPI mode 0 on `ui_in[7:5]` / `uo_out[7]`, f_SCK ≤ f_clk / 10. The port
writes instruction memory and registers, pushes and pops lane FIFOs, and reads raw
TDC snapshots. State is lost when the design is deselected, so the host reloads the
program after selecting it.

Full specification: `docs/spec.md` in the repository.

## How to test

1. Select the design, reset it, and run the clock at 50 MHz (timing is signed off
   at 50 MHz in all corners; 60 MHz meets timing at typical conditions only).
2. Copy `tools/vernier/board/vernier_host.py` to the demo board's RP2350 and run
   `import vernier_host; vernier_host.main()`. It bit-bangs the host SPI pins
   (SCK = `ui_in[7]`, MOSI = `ui_in[6]`, CS_N = `ui_in[5]`, MISO = `uo_out[7]`)
   and serves a line protocol on USB serial.
   On the PC: `python tools/vernier_cli.py --port <tty> load programs/uart_tx.vasm`
   (assembles with `tools/vasm.py` and loads through the `tools/vernier` loader).
3. Reading register 0x00 must return `0x5601`
   (`python tools/vernier_cli.py --port <tty> read 0x00`).
4. UART example: push bytes into lane 0's TX FIFO and watch `uo_out[0]` at the
   configured baud rate (115200 by default).
5. TDC example: load `programs/tdc_stream.vasm`, feed a signal into `uio[0]` and
   read (coarse, fine) timestamp pairs from lane 0's RX FIFO. Calibrate with
   `tools/calib` (clk/2 and ring-oscillator sources, see `docs/tdc.md`).
6. More programs (SPI modes 0–3, I2C, 1-Wire, WS2812, SPI target, TDC pulse
   width): `docs/programs.md`.

## External hardware

- An RP2350 (on the demo board) acting as SPI host.
- For I2C and 1-Wire: pull-up resistors on the `uio` pins in use (a Pmod).
- For WS2812: a level shifter to 5 V if the LED strip needs it.
- Optional: a logic analyzer to observe the protocol pins.
