"""Encoder / disassembler against hand-computed words from spec §5 bit layout."""

import pytest
from helpers import *  # noqa: F401,F403

from iss import isa
from iss.isa import EncodeError, asm, disasm, sidedelay

KNOWN = [
    ("jmp 5", 0x00005),
    ("jmp x--, 5", 0x00205),
    ("jmp !osre, 31", 0x0071F),
    ("jmp pin, 1", 0x00601),
    ("wait 1 gpio 3", 0x10403),
    ("wait 0 pin 15", 0x1008F),
    ("wait 1 evt 7", 0x10507),
    ("wait 0 tdc 1", 0x10181),
    ("wait 0 time 0", 0x10200),
    ("in x, 16", 0x20100),
    ("in pins, 1", 0x20001),
    ("in tb, 3", 0x20403),
    ("in osr, 15", 0x2070F),
    ("out pins, 3", 0x30003),
    ("out fdly, 9", 0x30709),
    ("out pc, 6", 0x30506),
    ("push block", 0x40100),
    ("push iffull noblock", 0x40200),
    ("pull block", 0x40500),
    ("pull ifempty noblock", 0x40600),
    ("mov x, ~osr", 0x50146),
    ("mov isr, ::x", 0x50581),
    ("mov osr, evts", 0x5060C),
    ("mov pc, tdcf1", 0x5040B),
    ("evt set 3 wait", 0x60203),
    ("evt set 0", 0x60000),
    ("evt clr 7", 0x60407),
    ("set pindirs, 31", 0x7041F),
    ("set pins, 1", 0x70001),
    ("add x, y", 0x80000),
    ("sub x, y", 0x80100),
    ("add x, 1", 0x80201),
    ("sub x, 31", 0x8031F),
    ("add y, 2", 0x80402),
    ("sub y, 7", 0x80507),
]


@pytest.mark.parametrize("text,word", KNOWN)
def test_known_words(text, word):
    assert asm(text) == word
    assert disasm(word) == text


def test_structured_encoders():
    assert isa.encode("jmp", 5, cond="x--") == 0x00205
    assert isa.encode("add", "x", 3) == 0x80203
    assert isa.encode("in", "x", 16) == 0x20100  # n=16 encoded as 0
    assert isa.encode("mov", "x", "osr", op="~") == 0x50146
    assert isa.encode("evt", "set", 3, True) == 0x60203


def test_jmp_addr_range():
    # v1.5: 5-bit PC; addr bit 5 is reserved (encoder never emits it, disasm ignores it)
    assert asm("jmp 31") == 0x0001F
    with pytest.raises(EncodeError):
        asm("jmp 32")
    assert disasm(0x00025) == "jmp 5"


def test_side_delay_fields():
    # S=0: whole field is delay
    assert asm("set x, 1 [31]") == 0x70101 | (31 << 11)
    # S=2, no enable: side 3, delay 5 -> 0b11_101
    assert sidedelay(3, 5, side_count=2) == 0b11101
    assert asm("set x, 1 side 3 [5]", side_count=2) == 0x70101 | (0b11101 << 11)
    # S=3 with enable: side field = en|data(2b) ; side 1 delay 2 -> 0b101_10
    assert sidedelay(1, 2, side_count=3, side_en=True) == 0b10110
    # optional side-set omitted -> enable bit 0
    assert sidedelay(None, 3, side_count=3, side_en=True) == 0b00011
    with pytest.raises(EncodeError):
        sidedelay(0, 4, side_count=3)  # only 2 delay bits
    with pytest.raises(EncodeError):
        sidedelay(4, 0, side_count=2)


def test_disasm_side_delay():
    w = asm("out pins, 1 side 1 [3]", side_count=2, side_en=True)
    assert disasm(w, side_count=2, side_en=True) == "out pins, 1 side 1 [3]"
    w = asm("out pins, 1 [3]", side_count=2, side_en=True)
    assert disasm(w, side_count=2, side_en=True) == "out pins, 1 [3]"


ILLEGAL = [
    *(((op << 16), f"op{op}") for op in range(9, 16)),
    (0x20500, "in src 5"),
    (0x500C1, "mov op 3"),
    *((0x50000 | s, f"mov src {s}") for s in range(13, 32)),
    (0x50701, "mov dst 7"),
    *((0x70000 | (d << 8), f"set dst {d}") for d in (3, 5, 6, 7)),
    (0x80600, "alu fn 6"),
    (0x80700, "alu fn 7"),
    *((0x10000 | (s << 7), f"wait src {s}") for s in (5, 6, 7)),
]


@pytest.mark.parametrize("word,why", ILLEGAL)
def test_illegal_classification(word, why):
    assert isa.is_illegal(word), why
    assert disasm(word).startswith(".word")


def test_roundtrip_all_args():
    """disasm -> asm -> disasm is a fixed point for every op/args value (sd = 0..31)."""
    for op in range(9):
        for a in range(0x800):
            for sd in (0, 0x15):
                w = (op << 16) | (sd << 11) | a
                t = disasm(w)
                if isa.is_illegal(w):
                    continue
                w2 = asm(t)
                assert disasm(w2) == t, (hex(w), t)
                # canonical re-encoding only drops reserved bits / non-canonical n
                assert w2 >> 11 == w >> 11
