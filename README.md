![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# Vernier

A reprogrammable protocol emulator ASIC with sub-cycle timestamps, for the Jane
Street × Tiny Tapeout protocol emulator competition (IHP CMOS5L, 8×4 tiles,
50 MHz).

No protocol is built into the silicon. Four PIO-style lanes run programs of
20-bit instructions that a host loads over SPI. UART, SPI (modes 0–3,
controller and target), I2C, 1-Wire and WS2812 are short programs, and new
ones can be written after fabrication. Two on-chip TDC channels timestamp input
edges with ~50–120 ps resolution, so lanes can measure pulse widths and phase
well below the 20 ns clock period. The host calibrates the TDC on the chip with
a clk/2 source and a ring oscillator.

## Status

- **GDS:** passes the Tiny Tapeout flow: harden, gate-level test and precheck.
  Signoff setup slack is +0.2 ns at the slow corner, +7.6 ns typical. 55 % of the
  8×4 area is used after place and route.
- **Simulation:** 106 cocotb tests pass on the RTL, among them a random
  RTL-vs-ISS lockstep at 100 % of 382 reachable instruction-coverage bins and a
  host-port fuzz test. Gate-level tests pass with 0, 1 and random flop
  initialisation.
- **Formal:** SymbiYosys properties on the RTL, including a firmware × RTL proof
  for the UART transmitter (`formal/`).
- **Silicon:** none yet. The demo-board bridge is tested against the RTL only.

## Documentation

| Document | Contents |
|----------|----------|
| [docs/writeup.md](docs/writeup.md) | Start here: summary for judges |
| [docs/architecture.md](docs/architecture.md) | Blocks, area, timing closure, design decisions |
| [docs/isa.md](docs/isa.md) | Programmer's guide, assembler, tutorial |
| [docs/programs.md](docs/programs.md) | Every example program: size, rates, limits, tests |
| [docs/tdc.md](docs/tdc.md) | TDC circuit, calibration, post-layout tap delays, accuracy |
| [docs/verification.md](docs/verification.md) | Verification strategy and results |
| [docs/ai_usage.md](docs/ai_usage.md) | How AI tools were used |
| [docs/spec.md](docs/spec.md) | Normative specification (registers, ISA, timing) |
| [docs/status.md](docs/status.md) | Project status and debug list |
| [docs/info.md](docs/info.md) | Tiny Tapeout datasheet page |

## Repository

```
src/        RTL (Verilog), SDC, LibreLane config
programs/   example programs (.vasm)
tools/      vasm.py assembler, vernier host library, calib, demo-board bridge, CLI
test/       cocotb tests, ISS, bus models, coverage
formal/     SymbiYosys properties
scripts/    local synthesis, STA, gate-level and X-init runs, coverage, formal
```

## Quick start

```sh
python -m venv .venv && .venv/bin/pip install -r test/requirements.txt
source scripts/env.sh                  # project-local caches, venv

python tools/vasm.py programs/uart_tx.vasm -o /tmp/uart_tx.json    # assemble
cd test && make COCOTB_TEST_MODULES=test_proto_uart                 # simulate one module
cd test && make                                                    # full regression (~30 min)
bash scripts/formal.sh                                             # formal properties
```

On the demo board: copy `tools/vernier/board/vernier_host.py` to the RP2350,
run `import vernier_host; vernier_host.main()`, then from the PC:

```sh
python tools/vernier_cli.py --port /dev/ttyACM0 load programs/uart_tx.vasm -D BAUD=115200
python tools/vernier_cli.py --port /dev/ttyACM0 txf 0 0x48 0x69
```

## License

Apache-2.0. Based on the Tiny Tapeout IHP Verilog template.
