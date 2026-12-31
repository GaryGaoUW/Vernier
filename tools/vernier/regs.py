"""Vernier register map (docs/spec.md section 3), as data.

This table is the single source of truth for register addresses, field
positions, access types and reset values used by the loader and the tests.

Access codes (per field):
    R    read-only; host writes are ignored
    RW   read/write
    W    write-only; reads 0
    W1P  write-1 pulse; reads 0
    W1C  read; writing 1 clears the bit, writing 0 has no effect

Generated module-level constants (examples):
    CTRL                     -> 0x01               (register address)
    CTRL_EN_SHIFT/_WIDTH/_MASK -> 0 / 4 / 0x000F   (field, mask already shifted)
    LANE_CLKDIV_INT          -> 0x0                (lane register offset)
    LANE1_CLKDIV_INT         -> 0x20               (absolute address)
    LANE_SHIFTCTRL_AUTOPUSH_MASK -> 0x0001         (lane field)
    TDC_TCTRL / TDC1_TCTRL   -> 0x0 / 0x58
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Tuple

# ---------------------------------------------------------------------------
# Global parameters (spec section 1)
# ---------------------------------------------------------------------------
IMEM_DEPTH = 32  # spec v1.5 (5-bit PC)
IMEM_WORD_BITS = 20
NLANES = 4
FIFO_DEPTH = 4
NTAPS = 384
NTDC = 2
SNAPSHOT_BYTES = NTAPS // 8  # 48

ID_VALUE = 0x5601

LANE_BASE = 0x10
LANE_STRIDE = 0x10
TDC_BASE = 0x50
TDC_STRIDE = 0x08

# ---------------------------------------------------------------------------
# Host port commands (spec section 2)
# ---------------------------------------------------------------------------
CMD_WRITE_IMEM = 0x01
# 0x02 (READ_IMEM) was removed in spec v1.5; it is now an unknown command.
CMD_WRITE_REG = 0x03
CMD_READ_REG = 0x04
CMD_TXF_WRITE = 0x05
CMD_RXF_READ = 0x06
CMD_TDC_SNAPSHOT = 0x07

ACCESS_CODES = ("R", "RW", "W", "W1P", "W1C")


@dataclass(frozen=True)
class Field:
    name: str
    lsb: int
    width: int
    access: str
    reset: int = 0  # field-relative reset value

    @property
    def mask(self) -> int:
        """Mask of this field within the 16-bit register (already shifted)."""
        return ((1 << self.width) - 1) << self.lsb

    def get(self, value: int) -> int:
        return (value >> self.lsb) & ((1 << self.width) - 1)

    def put(self, value: int) -> int:
        if not 0 <= value < (1 << self.width):
            raise ValueError(f"field {self.name}: value {value} does not fit in {self.width} bits")
        return value << self.lsb


@dataclass(frozen=True)
class Register:
    name: str
    addr: int
    fields: Tuple[Field, ...]
    note: str = ""

    # --- derived masks --------------------------------------------------
    def _mask(self, codes) -> int:
        m = 0
        for f in self.fields:
            if f.access in codes:
                m |= f.mask
        return m

    @property
    def read_mask(self) -> int:
        """Bits that may read non-zero."""
        return self._mask(("R", "RW", "W1C"))

    @property
    def rw_mask(self) -> int:
        """Bits that read back what the host wrote."""
        return self._mask(("RW",))

    @property
    def writable_mask(self) -> int:
        """Bits where a host write has any effect."""
        return self._mask(("RW", "W", "W1P", "W1C"))

    @property
    def is_writable(self) -> bool:
        return self.writable_mask != 0

    @property
    def is_read_only(self) -> bool:
        return not self.is_writable

    @property
    def reset(self) -> int:
        """Value read right after reset (write-only/pulse fields read 0)."""
        v = 0
        for f in self.fields:
            if f.access in ("R", "RW", "W1C"):
                v |= f.reset << f.lsb
        return v

    def field(self, name: str) -> Field:
        for f in self.fields:
            if f.name == name:
                return f
        raise KeyError(f"{self.name} has no field {name}")


def _F(name, lsb, width, access, reset=0) -> Field:
    return Field(name, lsb, width, access, reset)


# ---------------------------------------------------------------------------
# Spec section 3.1: global registers
# ---------------------------------------------------------------------------
_OWNER_LO_FIELDS = tuple(_F(f"P{p}", 2 * p, 2, "RW") for p in range(8))
_OWNER_HI_FIELDS = tuple(_F(f"P{p + 8}", 2 * p, 2, "RW") for p in range(8))

GLOBAL_REGS: Tuple[Register, ...] = (
    Register("ID", 0x00, (_F("ID", 0, 16, "R", ID_VALUE),)),
    Register("CTRL", 0x01, (
        _F("EN", 0, 4, "RW"),
        _F("RESTART", 4, 4, "W1P"),
        _F("FCLR", 8, 4, "W1P"),
        _F("TB_RST", 12, 1, "W1P"),
        _F("DIV_RST", 13, 1, "W1P"),
    )),
    Register("FSTAT", 0x02, (
        _F("RX_NOT_EMPTY", 0, 4, "R"),
        _F("RX_FULL", 4, 4, "R"),
        _F("TX_EMPTY", 8, 4, "R", 0xF),
        _F("TX_FULL", 12, 4, "R"),
    )),
    Register("FLAGS", 0x03, (
        _F("TXOVF", 0, 4, "W1C"),
        _F("RXUNF", 4, 4, "W1C"),
        _F("HALT", 8, 4, "W1C"),
        _F("TDC0_OVR", 12, 1, "W1C"),
        _F("TDC1_OVR", 13, 1, "W1C"),
    )),
    Register("OWNER_LO", 0x04, _OWNER_LO_FIELDS),
    Register("OWNER_HI", 0x05, _OWNER_HI_FIELDS),
    Register("EVT", 0x06, (_F("EVT", 0, 8, "RW"),)),
    Register("TB", 0x07, (_F("TB", 0, 16, "R"),), note="free-running timebase"),
    Register("FDLY", 0x08, (_F("TAP", 0, 9, "RW"), _F("EN", 15, 1, "RW"))),
    Register("RO", 0x09, (_F("EN", 0, 1, "RW"),)),
)

# ---------------------------------------------------------------------------
# Spec section 3.2: lane registers (offsets)
# ---------------------------------------------------------------------------
LANE_REGS: Tuple[Register, ...] = (
    Register("CLKDIV_INT", 0x0, (_F("INT", 0, 16, "RW", 1),)),
    Register("CLKDIV_FRAC", 0x1, (_F("FRAC", 0, 8, "RW"),)),
    Register("EXECCTRL", 0x2, (
        _F("WRAP_TOP", 0, 6, "RW", 31),
        _F("WRAP_BOTTOM", 6, 6, "RW"),
        _F("JMP_PIN", 12, 4, "RW"),
    )),
    Register("SHIFTCTRL", 0x3, (
        _F("AUTOPUSH", 0, 1, "RW"),
        _F("AUTOPULL", 1, 1, "RW"),
        _F("IN_SHR", 2, 1, "RW"),
        _F("OUT_SHR", 3, 1, "RW"),
        _F("PUSH_THR", 4, 5, "RW"),
        _F("PULL_THR", 9, 5, "RW"),
        _F("SIDE_EN", 14, 1, "RW"),
        _F("SIDE_PINDIR", 15, 1, "RW"),
    )),
    Register("PINCTRL0", 0x4, (
        _F("OUT_BASE", 0, 4, "RW"),
        _F("OUT_COUNT", 4, 5, "RW"),
        _F("SET_BASE", 9, 4, "RW"),
        _F("SET_COUNT", 13, 3, "RW"),
    )),
    Register("PINCTRL1", 0x5, (
        _F("IN_BASE", 0, 4, "RW"),
        _F("SIDE_BASE", 4, 4, "RW"),
        _F("SIDE_COUNT", 8, 3, "RW"),
    )),
    Register("START", 0x6, (_F("START", 0, 5, "RW"),)),
    Register("PC", 0x7, (
        _F("PC", 0, 5, "R"),
        _F("STALLED", 8, 1, "R"),
        _F("HALTED", 9, 1, "R"),
    )),
    Register("INSTR_HI", 0x8, (_F("INSTR_HI", 0, 4, "RW"),),
             note="bits [19:16] of the forced instruction (held), spec 5.9"),
    Register("INSTR_LO", 0x9, (_F("INSTR_LO", 0, 16, "W"),),
             note="bits [15:0]; the write triggers the forced instruction, spec 5.9"),
    Register("X", 0xA, (_F("X", 0, 16, "R"),)),
    Register("Y", 0xB, (_F("Y", 0, 16, "R"),)),
)

# ---------------------------------------------------------------------------
# Spec section 3.3: TDC channel registers (offsets)
# ---------------------------------------------------------------------------
TDC_REGS: Tuple[Register, ...] = (
    Register("TCTRL", 0x0, (
        _F("SRC", 0, 4, "RW"),
        _F("EN", 4, 1, "RW"),
        _F("OWNER", 5, 2, "RW"),
        _F("FREEZE", 7, 1, "RW"),
        _F("RISE_EN", 8, 1, "RW", 1),
        _F("FALL_EN", 9, 1, "RW", 1),
        _F("GLITCH_EN", 10, 1, "RW", 1),
    )),
    Register("WINDOW", 0x1, (_F("W", 0, 9, "RW", 383),)),
    Register("EVCOUNT", 0x2, (_F("EVCOUNT", 0, 16, "R"),)),
    Register("GLCOUNT", 0x3, (_F("GLCOUNT", 0, 16, "R"),)),
    Register("LAST_C", 0x4, (_F("LAST_C", 0, 16, "R"),)),
    Register("LAST_F", 0x5, (_F("LAST_F", 0, 16, "R"),)),
)

TDC_SRC_UI = tuple(range(0, 5))        # ui_in[0..4]
TDC_SRC_CLKDIV2 = 5
TDC_SRC_RO = 6
TDC_SRC_ZERO = 7
TDC_SRC_UIO = tuple(range(8, 16))      # uio_in[0..7]


def lane_addr(lane: int, name: str) -> int:
    if not 0 <= lane < NLANES:
        raise ValueError(f"lane {lane} out of range")
    return LANE_BASE + LANE_STRIDE * lane + _LANE_BY_NAME[name].addr


def tdc_addr(ch: int, name: str) -> int:
    if not 0 <= ch < NTDC:
        raise ValueError(f"TDC channel {ch} out of range")
    return TDC_BASE + TDC_STRIDE * ch + _TDC_BY_NAME[name].addr


_LANE_BY_NAME = {r.name: r for r in LANE_REGS}
_TDC_BY_NAME = {r.name: r for r in TDC_REGS}


@dataclass(frozen=True)
class MappedRegister:
    """A register instance at an absolute address."""
    name: str          # e.g. "CTRL", "LANE2_SHIFTCTRL", "TDC1_WINDOW"
    addr: int
    reg: Register      # template (fields, access, reset)
    group: str         # "global", "lane", "tdc"
    index: int = 0     # lane / channel number


def _build_map() -> Dict[int, MappedRegister]:
    m: Dict[int, MappedRegister] = {}
    for r in GLOBAL_REGS:
        m[r.addr] = MappedRegister(r.name, r.addr, r, "global")
    for n in range(NLANES):
        for r in LANE_REGS:
            a = LANE_BASE + LANE_STRIDE * n + r.addr
            m[a] = MappedRegister(f"LANE{n}_{r.name}", a, r, "lane", n)
    for c in range(NTDC):
        for r in TDC_REGS:
            a = TDC_BASE + TDC_STRIDE * c + r.addr
            m[a] = MappedRegister(f"TDC{c}_{r.name}", a, r, "tdc", c)
    return m


REG_MAP: Dict[int, MappedRegister] = _build_map()
REG_BY_NAME: Dict[str, MappedRegister] = {r.name: r for r in REG_MAP.values()}
UNMAPPED_ADDRS: List[int] = [a for a in range(256) if a not in REG_MAP]


def reg(addr_or_name) -> MappedRegister:
    if isinstance(addr_or_name, str):
        return REG_BY_NAME[addr_or_name]
    return REG_MAP[addr_or_name]


# ---------------------------------------------------------------------------
# Generate module-level constants
# ---------------------------------------------------------------------------
def _export_constants() -> Dict[str, int]:
    out: Dict[str, int] = {}

    def fields(prefix: str, r: Register) -> None:
        for f in r.fields:
            out[f"{prefix}_{f.name}_SHIFT"] = f.lsb
            out[f"{prefix}_{f.name}_WIDTH"] = f.width
            out[f"{prefix}_{f.name}_MASK"] = f.mask

    for r in GLOBAL_REGS:
        out[r.name] = r.addr
        fields(r.name, r)
    for r in LANE_REGS:
        out[f"LANE_{r.name}"] = r.addr
        fields(f"LANE_{r.name}", r)
        for n in range(NLANES):
            out[f"LANE{n}_{r.name}"] = lane_addr(n, r.name)
    for r in TDC_REGS:
        out[f"TDC_{r.name}"] = r.addr
        fields(f"TDC_{r.name}", r)
        for c in range(NTDC):
            out[f"TDC{c}_{r.name}"] = tdc_addr(c, r.name)
    return out


CONSTANTS: Dict[str, int] = _export_constants()
globals().update(CONSTANTS)
