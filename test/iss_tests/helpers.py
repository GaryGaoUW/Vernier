"""Shared helpers for ISS unit tests."""

import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from iss import LaneCfg, Vernier, assemble, ctrl, lane_base  # noqa: E402
from iss.model import R_CTRL  # noqa: E402


def boot(prog, cfg: LaneCfg | None = None, lane: int = 0, tx=(), regs=None, inputs=None,
          origin: int = 0, extra_lanes=None, en=None) -> Vernier:
    """Load `prog` (list of asm lines or words) at `origin` for `lane`, write the lane's
    config, preload TX, then CTRL = EN|RESTART|TB_RST|DIV_RST. Runs exactly one step
    (the commit edge). After it, TB = 0 and the next step() executes IMEM[START].

    extra_lanes: {lane: (prog_or_None, cfg, origin, tx)} for multi-lane tests.
    """
    v = Vernier()
    lanes = {lane: (prog, cfg or LaneCfg(), origin, tx)}
    lanes.update(extra_lanes or {})
    mask = 0
    for ln, (p, c, org, t) in lanes.items():
        mask |= 1 << ln
        if p:
            words = [w if isinstance(w, int) else None for w in p]
            if None in words:
                words = assemble(p, c.side_count, c.side_en)
            for i, w in enumerate(words):
                v.write_imem(org + i, w)
        for a, val in c.regs(ln).items():
            v.write_reg(a, val)
        for w in t:
            v.txf_push(ln, w)
    for a, val in (regs or {}).items():
        v.write_reg(a, val)
    if en is None:
        en = mask
    v.write_reg(R_CTRL, ctrl(en=en, restart=mask, tb_rst=True, div_rst=True))
    v.step(inputs)
    return v


def pins(ui=0, uio=0) -> dict:
    return {"ui_in": ui, "uio_in": uio}


def L(v: Vernier, n: int = 0):
    return v.lanes[n]


__all__ = ["boot", "pins", "L", "LaneCfg", "Vernier", "ctrl", "lane_base"]
