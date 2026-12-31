"""Cross-check: tools/vasm.py (main agent) vs. the ISS encoder (written independently).

Skipped if tools/vasm.py is absent. A failure here is a finding: one of the two
encoders disagrees with spec §5 / §4.5.
"""

import os
import sys

import pytest

from iss import isa
from iss.isa import asm, disasm

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
vasm = pytest.importorskip("vasm")


def _vasm_word(src: str) -> int:
    e = vasm.assemble(src).imem[0]
    return e["word"] if isinstance(e, dict) else e


def test_all_canonical_instructions_match():
    n = 0
    for op in range(9):
        for a in range(0x800):
            w = (op << 16) | a
            if isa.is_illegal(w):
                continue
            t = disasm(w)
            if asm(t) != w:
                continue  # non-canonical (reserved bits / n encoding)
            op_ = (w >> 16)
            src = (a >> 7) & 7
            if op_ == isa.OP_WAIT and ((src == 2 and (a & 15) > 7) or (src == 3 and (a & 15) > 1)
                                       or (src == 4 and (a & 15))):
                continue  # vasm rejects unused idx bits (stricter, not a mismatch)
            assert _vasm_word(f".program p\n{t}\n") == w, t
            n += 1
    assert n > 1100  # v1.5: 32 jump targets -> 1145 canonical words


@pytest.mark.parametrize("cnt,opt", [(c, o) for c in range(6) for o in (False, True)
                                     if not (o and c == 0) and c + o <= 5])
def test_side_set_and_delay_fields_match(cnt, opt):
    # vasm `.side_set N opt` = N data bits + enable bit -> SIDE_COUNT = N + 1
    S = cnt + int(opt)
    d = f".side_set {cnt}{' opt' if opt else ''}" if cnt else ""
    dmax = (1 << (5 - S)) - 1
    sides = [None] if cnt == 0 else ([None] if opt else []) + list(range(1 << cnt))
    for side in sides:
        for dl in sorted({0, dmax}):
            line = "set x, 1" + (f" side {side}" if side is not None else "") + \
                   (f" [{dl}]" if dl else "")
            assert _vasm_word(f".program p\n{d}\n{line}\n") == asm(line, S, opt), (d, line)
