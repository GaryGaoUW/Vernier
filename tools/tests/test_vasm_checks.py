"""Assembler input checks (tools/vasm.py): errors instead of silent misassembly."""

import pytest

import vasm

BASE = """
.define SCL 8
.program p
top:
    set pins, 1
    jmp top
.lane 0 {opts}
"""


def asm(opts):
    return vasm.assemble(BASE.format(opts=opts), "t.vasm", 50e6, None)


def test_owns_range_and_list():
    img = vasm.image_dict(asm("owns=8-9,1"))
    assert img["regs"]  # assembles


def test_owns_empty_range_is_an_error():
    # 'SCL-1' reads as the range 8..1, which would own no pin
    with pytest.raises(vasm.AsmError, match="empty pin range"):
        asm("owns=SCL-1")


def test_start_label_and_number():
    vasm.image_dict(asm("start=top"))
    vasm.image_dict(asm("start=1"))


def test_start_outside_program_is_an_error():
    with pytest.raises(vasm.AsmError, match="outside program"):
        asm("start=5")


def test_cli_defines_accept_expressions():
    import importlib.util
    from pathlib import Path

    path = Path(__file__).resolve().parents[1] / "vernier_cli.py"
    spec = importlib.util.spec_from_file_location("vernier_cli", path)
    cli = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cli)
    assert cli._defines(["BAUD=115200", "T1=8*2", "F=1e6"]) == {"BAUD": 115200, "T1": 16, "F": 1e6}
