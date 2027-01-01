"""Functional coverage of the lane ISA, sampled from the golden ISS (test/iss).

The ISS decodes every instruction it executes (`Vernier._execute`). A subclass
(`coverage_iss(cov)`) wraps that method and `step()` and counts bins; the ISS
semantics are untouched. Because test_isa.py runs the ISS in lockstep with the
DUT and fails on any pin or end-state mismatch, a bin hit in a passing run is a
behaviour the DUT was checked against.

Bins are listed in `bins()` (group -> keys); `UNREACHABLE` names the bins that
cannot be hit in the DUT lockstep by construction, with the reason. They are
reported but excluded from the coverage percentage.

Used by test/test_isa.py (report in test/sim_build/coverage/) and
scripts/coverage.sh. No cocotb dependency: also usable in ISS-only runs.
Import it as a plain module (`test/coverage` on sys.path, `import isa_cov`):
the directory is not a package, so it cannot shadow coverage.py.
"""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

from iss import isa
from iss.model import R_CTRL, Vernier

JMP_CONDS = ["always", "!x", "x--", "!y", "y--", "x!=y", "pin", "!osre"]
WAIT_SRCS = ["gpio", "pin", "evt", "tdc", "time"]
IN_SRCS = {0: "pins", 1: "x", 2: "y", 3: "null", 4: "tb", 6: "isr", 7: "osr"}
OUT_DSTS = ["pins", "x", "y", "null", "pindirs", "pc", "isr", "fdly"]
MOV_DSTS = ["pins", "x", "y", "fdly", "pc", "isr", "osr"]
MOV_OPS = ["none", "inv", "rev"]
MOV_SRCS = ["pins", "x", "y", "null", "status", "isr", "osr", "tb",
            "tdcc0", "tdcf0", "tdcc1", "tdcf1", "evts"]
SET_DSTS = {0: "pins", 1: "x", 2: "y", 4: "pindirs"}
ALU_FNS = ["x+=y", "x-=y", "x+=imm", "x-=imm", "y+=imm", "y-=imm"]
ILLEGAL = ["op9-15", "wait.src5-7", "in.src5", "mov.op3", "mov.src13-31", "mov.dst7",
           "set.dst3/5-7", "alu.fn6-7"]


def bins() -> dict:
    g = {}
    g["jmp"] = ["jmp.always.taken"] + [f"jmp.{c}.{t}" for c in JMP_CONDS[1:]
                                       for t in ("taken", "not_taken")]
    g["wait"] = [f"wait.{s}.pol{p}.{k}" for s in WAIT_SRCS for p in (0, 1)
                 for k in ("done", "stall")]
    g["in"] = [f"in.{s}" for s in IN_SRCS.values()]
    g["out"] = [f"out.{d}" for d in OUT_DSTS]
    g["pushpull"] = ([f"{pp}.{c}.{b}" for pp, cn in (("push", "iffull"), ("pull", "ifempty"))
                      for c in ("-", cn) for b in ("noblock", "block")]
                     + ["push.iffull_skip", "push.full_drop", "pull.ifempty_skip",
                        "pull.empty_x"])
    g["mov"] = [f"mov.{d}.{o}.{s}" for d in MOV_DSTS for o in MOV_OPS for s in MOV_SRCS]
    g["evt"] = ["evt.set", "evt.set_wait", "evt.clr", "evt.clr_wait"]
    g["set"] = [f"set.{d}" for d in SET_DSTS.values()]
    g["alu"] = [f"alu.{f}" for f in ALU_FNS]
    g["sideset"] = ["side.absent", "side.data", "side.enabled", "side.suppressed",
                    "side.enable_only", "side.pindir", "side.on_stall"]
    g["delay"] = ["delay.nonzero", "delay.max"]
    g["stall"] = ["stall.wait", "stall.autopush_full", "stall.autopull_empty",
                  "stall.push_block", "stall.pull_block", "stall.evt_set_wait"]
    g["autopushpull"] = ["autopush.trigger", "autopull.trigger", "autopull.then_out_stall"]
    g["wrap"] = ["wrap.taken"]
    g["forced"] = ["forced.done", "forced.pc_write", "forced.stall_discarded",
                   "forced.halt", "forced.on_disabled_lane", "forced.on_halted_lane"]
    g["illegal"] = [f"illegal.{k}" for k in ILLEGAL]
    g["restart"] = ["restart.running", "restart.halted", "restart.stalled"]
    return g


# bin -> reason it cannot be hit in the DUT lockstep (test_isa.py)
UNREACHABLE = {
    "wait.tdc.pol1.done": "the lockstep has no TDC events: the ISS does not model the "
                          "delay line, so TDC valid is always 0 (TDC is covered by test_tdc.py)",
    "wait.tdc.pol0.stall": "same: TDC valid is always 0, so 'wait 0 tdc' never stalls",
    "autopull.then_out_stall": "by construction: after an autopull the OUT always completes "
                               "in the same tick (spec 5.4), there is no second stall point",
}


def _side_bins(ln, w: int, stalled: bool, hit) -> None:
    S = ln.side_count
    if S == 0:
        hit("side.absent")
        return
    f = (w >> 11) & 31
    side = f >> (5 - S)
    if ln.side_en:
        if not (side >> (S - 1)) & 1:
            hit("side.suppressed")
            return
        hit("side.enable_only" if S == 1 else "side.enabled")
        if S == 1:
            return
    else:
        hit("side.data")
    if ln.side_pindir:
        hit("side.pindir")
    if stalled:
        hit("side.on_stall")


class IsaCoverage:
    def __init__(self, name: str = "isa"):
        self.name = name
        self.hits: Counter = Counter()
        self.samples = 0          # execution attempts seen

    def hit(self, key: str) -> None:
        self.hits[key] += 1

    def merge(self, other: "IsaCoverage") -> None:
        self.hits.update(other.hits)
        self.samples += other.samples

    # ------------------------------------------------------------- sampling
    def sample(self, ln, w: int, o, forced: bool, ctx) -> None:
        """One execution attempt of word `w` by lane `ln` (state before commit)."""
        self.samples += 1
        hit = self.hit
        op = (w >> 16) & 15
        a = w & 0x7FF
        kind = o.kind
        if kind == "halt":
            hit(f"illegal.{_illegal_kind(w)}")
            if forced:
                hit("forced.halt")
            return
        if forced:
            if kind == "stall":
                hit("forced.stall_discarded")
                return
            hit("forced.done")
            if o.pc is not None:
                hit("forced.pc_write")
        done = kind == "done"
        if op == isa.OP_JMP:
            cond = (a >> 8) & 7
            if cond == 0:
                hit("jmp.always.taken")
            else:
                hit(f"jmp.{JMP_CONDS[cond]}.{'taken' if o.pc is not None else 'not_taken'}")
        elif op == isa.OP_WAIT:
            src, pol = (a >> 7) & 7, (a >> 10) & 1
            hit(f"wait.{WAIT_SRCS[src]}.pol{pol}.{kind}")
            if not done:
                hit("stall.wait")
        elif op == isa.OP_IN:
            hit(f"in.{IN_SRCS[(a >> 8) & 7]}")
            if not done:
                hit("stall.autopush_full")
            elif o.rx_push is not None:
                hit("autopush.trigger")
        elif op == isa.OP_OUT:
            hit(f"out.{OUT_DSTS[(a >> 8) & 7]}")
            if not done:
                hit("stall.autopull_empty")
            elif o.tx_pop:
                hit("autopull.trigger")
        elif op == isa.OP_PUSHPULL:
            is_pull, cond, block = (a >> 10) & 1, (a >> 9) & 1, (a >> 8) & 1
            pp = "pull" if is_pull else "push"
            cn = ("ifempty" if is_pull else "iffull") if cond else "-"
            hit(f"{pp}.{cn}.{'block' if block else 'noblock'}")
            if not done:
                hit(f"stall.{pp}_block")
            elif not o.regs:
                hit(f"{pp}.{'ifempty' if is_pull else 'iffull'}_skip")
            elif not is_pull and o.rx_push is None:
                hit("push.full_drop")
            elif is_pull and not o.tx_pop:
                hit("pull.empty_x")
        elif op == isa.OP_MOV:
            hit(f"mov.{MOV_DSTS[(a >> 8) & 7]}.{MOV_OPS[(a >> 6) & 3]}.{MOV_SRCS[a & 31]}")
        elif op == isa.OP_EVT:
            clr, wt = (a >> 10) & 1, (a >> 9) & 1
            if done:
                hit(f"evt.{'clr' if clr else 'set'}{'_wait' if wt else ''}")
            else:
                hit("stall.evt_set_wait")
        elif op == isa.OP_SET:
            hit(f"set.{SET_DSTS[(a >> 8) & 7]}")
        elif op == isa.OP_ALU:
            hit(f"alu.{ALU_FNS[(a >> 8) & 7]}")
        if forced:
            return
        _side_bins(ln, w, not done, hit)
        if done:
            _, delay = ln.side_set(w)
            if delay:
                hit("delay.nonzero")
                if delay == (1 << (5 - ln.side_count)) - 1:
                    hit("delay.max")
            if o.pc is None and ln.pc == ln.wrap_top:
                hit("wrap.taken")

    def sample_host(self, iss: Vernier) -> None:
        """Host ops queued for the next edge (RESTART / forced targets)."""
        for q in iss._host_q:
            if q[0] != "reg":
                continue
            addr, v = q[1], q[2]
            if addr == R_CTRL:
                for n, ln in enumerate(iss.lanes):
                    if (v >> (4 + n)) & 1 and (iss.en >> n) & 1:
                        self.hit("restart.halted" if ln.halted else "restart.running")
                        if ln.stalled and not ln.halted:
                            self.hit("restart.stalled")
            elif 0x10 <= addr < 0x50 and (addr & 15) == 9:   # INSTR_LO
                ln = iss.lanes[(addr - 0x10) >> 4]
                if not (iss.en >> ln.n) & 1:
                    self.hit("forced.on_disabled_lane")
                if ln.halted:
                    self.hit("forced.on_halted_lane")

    # ------------------------------------------------------------- reporting
    def summary(self) -> dict:
        groups = {}
        tot_c = tot_n = 0
        for grp, keys in bins().items():
            reach = [k for k in keys if k not in UNREACHABLE]
            cov = [k for k in reach if self.hits[k]]
            groups[grp] = {
                "covered": len(cov), "reachable": len(reach), "total": len(keys),
                "missing": [k for k in reach if not self.hits[k]],
                "unreachable": [k for k in keys if k in UNREACHABLE],
                "min_hits": min((self.hits[k] for k in reach), default=0),
            }
            tot_c += len(cov)
            tot_n += len(reach)
        known = {k for keys in bins().values() for k in keys}
        return {"name": self.name, "covered": tot_c, "reachable": tot_n,
                "percent": round(100.0 * tot_c / tot_n, 2) if tot_n else 100.0,
                "samples": self.samples, "groups": groups,
                "unreachable": UNREACHABLE,
                "unknown_keys": sorted(k for k in self.hits if k not in known),
                "hits": dict(sorted(self.hits.items()))}

    def table(self, meta: str = "") -> str:
        s = self.summary()
        lines = [f"ISA functional coverage [{self.name}] {meta}".rstrip(),
                 f"{'group':<14}{'covered':>9}{'reach':>7}{'min hits':>10}  missing",
                 "-" * 78]
        for grp, r in s["groups"].items():
            miss = ", ".join(r["missing"][:6]) + (" ..." if len(r["missing"]) > 6 else "")
            lines.append(f"{grp:<14}{r['covered']:>9}{r['reachable']:>7}{r['min_hits']:>10}  {miss}")
        lines.append("-" * 78)
        lines.append(f"{'TOTAL':<14}{s['covered']:>9}{s['reachable']:>7}   "
                     f"{s['percent']:.1f} %  ({s['samples']} execution attempts, "
                     f"{len(UNREACHABLE)} bins unreachable by construction)")
        if s["unknown_keys"]:
            lines.append(f"unknown keys (bin list out of date): {s['unknown_keys']}")
        return "\n".join(lines)

    def markdown(self, meta: str = "") -> str:
        s = self.summary()
        out = [f"# ISA functional coverage: {self.name}", "", meta, "",
               f"Total: **{s['covered']}/{s['reachable']} reachable bins "
               f"({s['percent']:.1f} %)**, {s['samples']} execution attempts.", "",
               "| Group | Covered | Reachable | Min hits | Missing |",
               "|-------|---------|-----------|----------|---------|"]
        for grp, r in s["groups"].items():
            out.append(f"| {grp} | {r['covered']} | {r['reachable']} | {r['min_hits']} | "
                       f"{', '.join(r['missing']) or '-'} |")
        out += ["", "## Unreachable by construction", ""]
        out += [f"- `{k}`: {v}" for k, v in UNREACHABLE.items()]
        out += ["", "## Hit counts", "", "| Bin | Hits |", "|-----|------|"]
        for grp, keys in bins().items():
            for k in keys:
                out.append(f"| `{k}` | {self.hits[k]} |")
        return "\n".join(out) + "\n"

    def write(self, outdir: Path, stem: str, meta: dict) -> tuple[Path, Path]:
        outdir.mkdir(parents=True, exist_ok=True)
        s = self.summary()
        s["meta"] = meta
        pj = outdir / f"{stem}.json"
        pm = outdir / f"{stem}.md"
        pj.write_text(json.dumps(s, indent=1) + "\n")
        pm.write_text(self.markdown(", ".join(f"{k}={v}" for k, v in meta.items())))
        return pj, pm


def _illegal_kind(w: int) -> str:
    op = (w >> 16) & 15
    a = w & 0x7FF
    if op >= 9:
        return "op9-15"
    if op == isa.OP_WAIT:
        return "wait.src5-7"
    if op == isa.OP_IN:
        return "in.src5"
    if op == isa.OP_MOV:
        if (a >> 6) & 3 == 3:
            return "mov.op3"
        if (a & 31) >= 13:
            return "mov.src13-31"
        return "mov.dst7"
    if op == isa.OP_SET:
        return "set.dst3/5-7"
    return "alu.fn6-7"


def coverage_iss(cov: IsaCoverage, base=Vernier):
    """ISS class that samples into `cov` (pass as iss_cls to test_isa.run_program)."""

    class CoverageVernier(base):
        def _execute(self, ln, w, ctx, forced):
            o = super()._execute(ln, w, ctx, forced)
            cov.sample(ln, w, o, forced, ctx)
            return o

        def step(self, inputs=None):
            if self._host_q:
                cov.sample_host(self)
            return super().step(inputs)

    return CoverageVernier


__all__ = ["IsaCoverage", "coverage_iss", "bins", "UNREACHABLE"]
