#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Command line for a Vernier chip on the Tiny Tapeout demo board.

The board must run tools/vernier/board/vernier_host.py (see its docstring).

    python tools/vernier_cli.py --port /dev/ttyACM0 load programs/uart_tx.vasm -D BAUD=9600
    python tools/vernier_cli.py --port /dev/ttyACM0 read 0x00 [n]
    python tools/vernier_cli.py --port /dev/ttyACM0 write 0x01 0x000f [...]
    python tools/vernier_cli.py --port /dev/ttyACM0 txf 0 0x41 0x42
    python tools/vernier_cli.py --port /dev/ttyACM0 rxf 1 [n]
    python tools/vernier_cli.py --port /dev/ttyACM0 clock 50e6
    python tools/vernier_cli.py --port /dev/ttyACM0 reset

``load`` accepts .vasm (assembled with --sysclk, default 50 MHz) or an image .json.
"""

import argparse
import asyncio
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import vasm  # noqa: E402
from vernier import Device, SerialTransport  # noqa: E402


def _int(s):
    return int(s, 0)


def _defines(items):
    """-D NAME=VALUE, VALUE evaluated like vasm.py -D (numbers or expressions)."""
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        out[k] = vasm.evaluate(v, {})
    return out


async def _run(a, t):
    d = Device(t)
    if a.cmd == "load":
        if a.file.endswith(".json"):
            img = json.loads(Path(a.file).read_text())
        else:
            img = vasm.image_dict(vasm.assemble_file(a.file, a.sysclk, _defines(a.define)))
        await d.load(img)
        print(f"loaded {a.file}: {len(img['imem'])} words")
    elif a.cmd == "read":
        vals = await d.read_reg(a.addr, a.n)
        for i, v in enumerate(vals):
            print(f"0x{(a.addr + i) & 0xFF:02x}: 0x{v:04x}")
    elif a.cmd == "write":
        await d.write_reg(a.addr, a.values)
    elif a.cmd == "txf":
        await d.txf_write(a.lane, a.words)
    elif a.cmd == "rxf":
        print(" ".join(f"0x{w:04x}" for w in await d.rxf_read(a.lane, a.n)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", required=True, help="demo board serial port")
    ap.add_argument("--sysclk", type=float, default=50e6, help="project clock for vasm (Hz)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("load")
    p.add_argument("file")
    p.add_argument("-D", "--define", action="append", help="NAME=VALUE for vasm")
    p = sub.add_parser("read")
    p.add_argument("addr", type=_int)
    p.add_argument("n", type=int, nargs="?", default=1)
    p = sub.add_parser("write")
    p.add_argument("addr", type=_int)
    p.add_argument("values", type=_int, nargs="+")
    p = sub.add_parser("txf")
    p.add_argument("lane", type=int)
    p.add_argument("words", type=_int, nargs="+")
    p = sub.add_parser("rxf")
    p.add_argument("lane", type=int)
    p.add_argument("n", type=int, nargs="?", default=1)
    p = sub.add_parser("clock")
    p.add_argument("hz", type=float)
    sub.add_parser("reset")
    a = ap.parse_args(argv)

    t = SerialTransport(a.port)
    if a.cmd == "clock":
        t.clock(a.hz)
    elif a.cmd == "reset":
        t.reset()
    else:
        asyncio.run(_run(a, t))
    return 0


if __name__ == "__main__":
    sys.exit(main())
