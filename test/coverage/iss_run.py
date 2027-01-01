"""ISS-only coverage run of the random ISA programs (no DUT, no cocotb).

Approximates the stimulus of test/test_isa.py (same programs, same random pin
activity per cycle, host transactions with the same SPI timing; the SPI pins
themselves and the load phase are not replayed). Used to tune the random generator quickly; the numbers reported
as coverage come from the DUT lockstep run (test_isa.py), which also checks
every hit bin against the RTL.

    python test/coverage/iss_run.py --seed 1 -n 50 [--cycles 2000] [--gen v1|v2]
"""

from __future__ import annotations

import argparse
import random
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))   # test/: iss, harness
sys.path.insert(0, str(HERE))          # isa_cov (this directory is not a package)

from isa_cov import IsaCoverage, coverage_iss  # noqa: E402
from iss.model import R_CTRL  # noqa: E402
from iss.programs import Program, load_into_iss  # noqa: E402


SPI_BIT = 10      # clk per SCK bit in test_isa.py (SPI_HALF = 5)
HOST_K = 3        # host write latency after the SCK rise of the last bit (spec 12)


def run_iss(p: Program, iss_cls) -> object:
    """Run `p` on the ISS. Host events use the SPI timing of test_isa.py's
    Lockstep.xfer (bit i of a transaction starting at cycle c rises at
    c + 10 + 10*i; a word commits HOST_K clk after the rise of its last bit, an
    RXF word pops HOST_K clk after the rise of its first bit; the next
    transaction starts when the previous one has ended). The SPI pins (CS_N,
    SCK, MOSI on ui_in[7:5]) follow the same waveform, so lane instructions
    that read those pins see what they see in the lockstep."""
    v = iss_cls()
    # lanes disabled while loading; load_into_iss ends with the enable write + 1 step
    load_into_iss(v, p)
    rng = random.Random(p.input_seed)
    ui_low = ext_low = 0
    hw = sorted(p.host_writes, key=lambda h: h[0])
    pending: dict = {}
    busy_until = 0

    def bits_of(tx: bytes) -> list:
        return [(b >> (7 - i)) & 1 for b in tx for i in range(8)]

    # Cycle 0 is the commit edge of the enable write: its SPI transaction
    # started 10 + 10*31 + HOST_K clk earlier and is still ending (CS_N low).
    en = p.enable_value()
    xf = (-(10 + SPI_BIT * 31 + HOST_K), bits_of(bytes([0x03, R_CTRL]) + en.to_bytes(2, "big")))
    # like run_program: CTRL = 0 over SPI after p.cycles, lanes run until it commits
    hw.append((p.cycles, R_CTRL, [0]))
    end = None
    cyc = -1

    def at(c, fn):
        pending.setdefault(c, []).append(fn)

    while end is None or cyc < end:
        cyc += 1
        while len(hw) > 1 and cyc >= p.cycles:
            hw.pop(0)      # run_program starts no host write after p.cycles
        if hw and cyc >= hw[0][0] and cyc >= busy_until:
            t, a, vals = hw.pop(0)
            if not hw:                       # the final CTRL = 0 write
                end = cyc + SPI_BIT * 32 + HOST_K
            if isinstance(a, tuple):
                head = bytes([0x05 if a[0] == "txf" else 0x06, a[1]])
                words = vals if a[0] == "txf" else [0] * vals
            else:
                head, words = bytes([0x03, a & 0xFF]), vals
            tx = head + b"".join((w & 0xFFFF).to_bytes(2, "big") for w in words)
            xf = (cyc, bits_of(tx))
            if isinstance(a, tuple) and a[0] == "rxf":
                bits = 16 + 16 * vals
                for i in range(vals):
                    at(cyc + 10 + SPI_BIT * (16 + 16 * i) + HOST_K, lambda ln=a[1]: v.rxf_pop(ln))
            else:
                bits = 16 + 16 * len(vals)
                for i, val in enumerate(vals):
                    if isinstance(a, tuple):
                        fn = (lambda ln=a[1], w=val: v.txf_push(ln, w))
                    else:
                        fn = (lambda r=(a + i) & 0xFF, w=val: v.write_reg(r, w))
                    at(cyc + SPI_BIT * (16 + 16 * (i + 1)) + HOST_K, fn)
            busy_until = cyc + SPI_BIT * bits + 20
        for fn in pending.pop(cyc, ()):
            fn()
        for b in (0, 1, 2, 3, 4, 6):
            if rng.random() < p.input_activity:
                ui_low ^= 1 << b
        for b in range(8):
            if rng.random() < p.ext_activity:
                ext_low ^= 1 << b
        ui = (ui_low & 0x5F) | (1 << 5)
        if xf is not None:
            rel, bits = cyc - xf[0], xf[1]
            n = len(bits)
            if rel < 5:                                   # CS_N low, MOSI = bit 0
                ui = (ui & 0x1F) | (bits[0] << 6)
            elif rel < 5 + SPI_BIT * n:                   # 5 clk SCK low, 5 clk high
                i, ph = divmod(rel - 5, SPI_BIT)
                ui = (ui & 0x1F) | (bits[i] << 6) | (int(ph >= SPI_BIT // 2) << 7)
            elif rel < 10 + SPI_BIT * n:                  # SCK low, MOSI 0, CS_N low
                ui &= 0x1F
        o = v.outputs
        bus = ~((o["uio_oe"] & ~o["uio_out"]) | ext_low) & 0xFF
        v.step({"ui_in": ui, "uio_in": bus})
    v.step()
    return v


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("-n", type=int, default=50)
    ap.add_argument("--cycles", type=int, default=2000)
    ap.add_argument("--gen", default="v2", choices=("v1", "v2"))
    ap.add_argument("--out", type=Path, default=None, help="write JSON/markdown report here")
    args = ap.parse_args(argv)
    from harness.isa_gen import program_list
    cov = IsaCoverage(f"iss-only gen={args.gen}")
    cls = coverage_iss(cov)
    t0 = time.time()
    for p in program_list(args.gen, args.seed, args.n, args.cycles):
        run_iss(p, cls)
    meta = f"seed={args.seed} N={args.n} cycles={args.cycles} ({time.time() - t0:.1f} s)"
    print(cov.table(meta))
    if args.out:
        cov.write(args.out, f"iss_{args.gen}", {"seed": args.seed, "N": args.n,
                                                "cycles": args.cycles, "gen": args.gen})
    return 0


if __name__ == "__main__":
    sys.exit(main())
