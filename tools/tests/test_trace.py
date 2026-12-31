"""Execution-based IMEM check helpers (tools/vernier/trace.py), pure-Python part.

The key property: the pin trace of a program differs from the expected one
whenever any IMEM word differs in an observable bit or sits at the wrong address,
so the cocotb checks built on it can fail."""

import random

import pytest

from vernier import regs as R
from vernier import trace as T


def fake_samples(imem, start, steps, pad=5):
    """What ideal hardware running ``imem`` would show (unwritten bits read 0)."""
    exp = T.expect(imem, start, steps)
    idle = [(0, 0, 0)] * pad
    return idle + [tuple(v for v, _ in s.exp) for s in exp] + idle


def program(seed=1):
    g = T.WordGen(random.Random(seed))
    return dict(enumerate(g.words(0, R.IMEM_DEPTH)))


def test_encodings_follow_spec():
    # spec 5.8 SET: op 7, [10:8] dst, [4:0] imm; side/delay [15:11]
    assert T.encode("setp", 0b10101, 0x13) == (7 << 16) | (0b10101 << 11) | 0x13
    assert T.encode("setd", 0, 0x1F) == (7 << 16) | (4 << 8) | 0x1F
    # spec 5.6 MOV: op 5, dst PINS 0, [7:6] op, src X = 1
    assert T.encode("mov", 1, 2) == (5 << 16) | (1 << 11) | (2 << 6) | 1
    # spec 5.1 JMP always; spec 5.8 ALU fn 2 = X += imm
    assert T.encode("jmp", 0, 31) == 31
    assert T.encode("addx", 0, 7) == (8 << 16) | (2 << 8) | 7
    assert T.TRACE_PINCTRL0 == 0xB088 and T.TRACE_PINCTRL1 == 0x0500
    assert [T.mov_low8(op, 3) for op in range(3)] == [0x03, 0xFC, 0x00]
    assert T.mov_low8(2, 0x0180) == 0x80 and T.mov_low8(1, 0x1234) == 0xCB


def test_decode_roundtrip_and_rejects():
    for kind in T.KINDS:
        for side in (0, 0x1F, 0x0A):
            for val in ((0, 1, 2) if kind == "mov" else (0, 5, 31)):
                assert T.decode(T.encode(kind, side, val)) == (kind, side, val)
    for bad in (0xF0000, 0x70020, 0x701A0, 0x500C1, 0x50101, 0x00100, 0x80400, 1 << 20):
        with pytest.raises(ValueError):
            T.decode(bad)


def test_wordgen_distinct_and_complement():
    g = T.WordGen(random.Random(7))
    ws = g.words(0, R.IMEM_DEPTH)
    keys = [T.obs_key(w, a) for a, w in enumerate(ws)]
    assert len(set(keys)) == len(keys)
    cs = [T.complement(w) for w in ws]
    assert len({T.obs_key(w, a) for a, w in enumerate(cs)}) == len(cs)
    for w, c in zip(ws, cs):
        k, s, v = T.decode(w)
        kc, sc, vc = T.decode(c)
        assert sc == s ^ 0x1F
        if k in ("setp", "setd"):
            assert {k, kc} == {"setp", "setd"} and vc == v ^ 0x1F
        if k == "mov":
            assert vc != v
    assert all(T.complement(T.complement(w)) == w for w in ws if T.decode(w)[0] != "mov")


def test_expect_flow_and_masks():
    imem = {0: T.encode("setp", 1, 9), 1: T.encode("jmp", 2, 5), 5: T.encode("setd", 3, 4),
            6: T.encode("mov", 4, 1), 7: T.encode("jmp", 5, 0)}
    st = T.expect(imem, 0, 7)
    assert [s.pc for s in st] == [0, 1, 5, 6, 7, 0, 1]
    assert st[0].exp == ((1, 0x1F), (9, 0x1F), (0, 0))
    assert st[2].exp == ((3, 0x1F), (9, 0x1F), (4, 0x1F))
    assert st[3].exp == ((4, 0x1F), (0xFC, 0xFF), (4, 0x1F))
    # addx changes what a later MOV shows
    imem = {0: T.encode("addx", 0, 5), 1: T.encode("mov", 0, 0), 2: T.encode("jmp", 0, 0)}
    assert [s.exp[1][0] for s in T.expect(imem, 0, 6)] == [0, 8, 8, 8, 13, 13]
    with pytest.raises(ValueError, match="IMEM\\[2\\]"):
        T.expect({0: T.encode("jmp", 0, 2)}, 0, 3)
    # wrap: 31 -> 0
    imem = {a: T.encode("setp", a, a) for a in range(R.IMEM_DEPTH)}
    assert [s.pc for s in T.expect(imem, 30, 4)] == [30, 31, 0, 1]


def test_find_accepts_ideal_trace():
    imem = program()
    for start in (0, 13):
        ok, why = T.find(fake_samples(imem, start, 40), T.expect(imem, start, 40))
        assert ok, why


def test_every_observable_bit_flip_is_detected():
    """Flip each bit of each word: the trace check must fail unless the
    flipped word is not a trace word (hardware would halt or misbehave: the
    cocotb helper also checks FLAGS.HALT) or the bit is the unused bit 5."""
    imem = program(3)
    exp = T.expect(imem, 0, R.IMEM_DEPTH + 8)
    undetected = []
    for a in range(R.IMEM_DEPTH):
        for b in range(20):
            bad = dict(imem)
            bad[a] ^= 1 << b
            try:
                samples = fake_samples(bad, 0, R.IMEM_DEPTH + 8)
            except ValueError:
                continue  # not one of the five kinds: different instruction
            ok, _ = T.find(samples, exp)
            if ok:
                undetected.append((a, b))
    assert all(b == 5 for _, b in undetected), undetected


def test_swapped_words_are_detected():
    imem = program(4)
    exp = T.expect(imem, 0, R.IMEM_DEPTH + 8)
    for a in range(R.IMEM_DEPTH):
        b = (a + 1) % R.IMEM_DEPTH
        bad = dict(imem)
        bad[a], bad[b] = bad[b], bad[a]
        try:
            samples = fake_samples(bad, 0, R.IMEM_DEPTH + 8)
        except ValueError:
            continue
        ok, _ = T.find(samples, exp)
        assert not ok, f"swap {a}<->{b} not detected"


def test_find_reports_first_mismatch():
    imem = program(5)
    bad = dict(imem)
    bad[9] = T.complement(bad[9])
    ok, why = T.find(fake_samples(bad, 0, 40), T.expect(imem, 0, 40))
    assert not ok and "PC=9" in why
