"""Smoke: every directed program and a batch of random programs run in the ISS."""

import random

import pytest
from helpers import Vernier  # noqa: F401

from iss import IMEM_DEPTH, isa
from iss.programs import DIRECTED, load_into_iss, random_program


def _run(p, cycles=None):
    v = Vernier()
    load_into_iss(v, p)
    rng = random.Random(p.input_seed)
    ui = 0x20
    hw = {c: (a, vals) for c, a, vals in p.host_writes}
    for c in range(cycles or p.cycles):
        if c in hw:
            a, vals = hw[c]
            for i, val in enumerate(vals):
                v.write_reg(a + i, val)
        for b in (0, 1, 2, 3, 4, 6):
            if rng.random() < p.input_activity:
                ui ^= 1 << b
        o = v.outputs
        bus = ~(o["uio_oe"] & ~o["uio_out"]) & 0xFF
        v.step({"ui_in": ui, "uio_in": bus})
    return v


@pytest.mark.parametrize("mk", DIRECTED, ids=lambda f: f.__name__)
def test_directed_programs_run(mk):
    p = mk()
    assert all(0 <= a < IMEM_DEPTH for a in p.imem), p.name
    v = _run(p)
    executed = sum(v.lanes[n].executed for n in p.lanes)
    assert executed >= 5, p.listing()


def test_directed_expectations_spot_checks():
    from iss.programs import p_illegal, p_jmp
    v = _run(p_illegal())
    assert [ln.halted for ln in v.lanes] == [True] * 4 and v.flags & 0xF00 == 0xF00
    assert v.lanes[0].pc == 2 and v.lanes[0].x == 3
    v = _run(p_jmp(), 50)
    assert v.lanes[0].x == 0xFFFF or v.lanes[0].pc >= 3


def test_random_programs_legal_and_active():
    total = 0
    for seed in range(40):
        p = random_program(seed, 500)
        assert sorted(p.imem) == list(range(IMEM_DEPTH)), seed  # 4 disjoint blocks, 32 words
        for a, w in p.imem.items():
            assert not isa.is_illegal(w), (seed, a)
        v = _run(p)
        assert not any(ln.halted for ln in v.lanes)
        total += sum(ln.executed for ln in v.lanes)
    assert total > 40 * 100


def test_random_program_reproducible():
    a, b = random_program(1234), random_program(1234)
    assert a.imem == b.imem and a.lanes == b.lanes and a.tx == b.tx
