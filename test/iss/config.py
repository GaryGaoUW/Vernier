"""Helpers that build register values from named fields (§3.1, §3.2)."""

from __future__ import annotations

from dataclasses import dataclass

from .model import (L_CLKDIV_FRAC, L_CLKDIV_INT, L_EXECCTRL, L_PINCTRL0, L_PINCTRL1,
                    L_SHIFTCTRL, L_START, lane_base)


def ctrl(en: int = 0, restart: int = 0, fclr: int = 0, tb_rst: bool = False,
         div_rst: bool = False) -> int:
    return ((en & 15) | ((restart & 15) << 4) | ((fclr & 15) << 8)
            | (int(tb_rst) << 12) | (int(div_rst) << 13))


@dataclass
class LaneCfg:
    clkdiv_int: int = 1
    clkdiv_frac: int = 0
    wrap_top: int = 31      # EXECCTRL reset value (v1.5)
    wrap_bottom: int = 0
    jmp_pin: int = 0
    autopush: bool = False
    autopull: bool = False
    in_shr: bool = False
    out_shr: bool = False
    push_thr: int = 0
    pull_thr: int = 0
    side_en: bool = False
    side_pindir: bool = False
    out_base: int = 0
    out_count: int = 0
    set_base: int = 0
    set_count: int = 0
    in_base: int = 0
    side_base: int = 0
    side_count: int = 0
    start: int = 0

    def values(self) -> dict[int, int]:
        """offset -> value for the 7 RW config registers."""
        return {
            L_CLKDIV_INT: self.clkdiv_int & 0xFFFF,
            L_CLKDIV_FRAC: self.clkdiv_frac & 0xFF,
            L_EXECCTRL: (self.wrap_top & 63) | ((self.wrap_bottom & 63) << 6)
            | ((self.jmp_pin & 15) << 12),
            L_SHIFTCTRL: int(self.autopush) | (int(self.autopull) << 1)
            | (int(self.in_shr) << 2) | (int(self.out_shr) << 3)
            | ((self.push_thr & 31) << 4) | ((self.pull_thr & 31) << 9)
            | (int(self.side_en) << 14) | (int(self.side_pindir) << 15),
            L_PINCTRL0: (self.out_base & 15) | ((self.out_count & 31) << 4)
            | ((self.set_base & 15) << 9) | ((self.set_count & 7) << 13),
            L_PINCTRL1: (self.in_base & 15) | ((self.side_base & 15) << 4)
            | ((self.side_count & 7) << 8),
            L_START: self.start & 31,
        }

    def regs(self, lane: int) -> dict[int, int]:
        """absolute register address -> value."""
        b = lane_base(lane)
        return {b + off: v for off, v in self.values().items()}

    def regs_list(self, lane: int) -> list[int]:
        """Values for one auto-increment WRITE_REG burst starting at lane base + 0."""
        v = self.values()
        return [v[i] for i in range(7)]
