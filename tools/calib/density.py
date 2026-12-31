# SPDX-License-Identifier: Apache-2.0
"""Code-density calibration of the TDC fine code (spec 6.2, 6.3).

Model. Tap i switches D_i after the input edge (D_i = d_0 + ... + d_i). An
edge that arrives Delta before the sampling clock edge gets the fine code
k = number of taps with D_i <= Delta, i.e. code k covers D_(k-1) <= Delta < D_k,
a bin of width d_k. Edges are reported in the first sample where tap 0 has
switched, so Delta lies in [d_0, d_0 + T): the codes seen tile exactly one
clock period T.

With a source uncorrelated to the clock (ring oscillator, random-phase
edges), Delta is uniform over that period, so
    width_k = T * count_k / N.
d_0 itself is not observable; it is a constant that ends up in the
timestamp offset C (spec 6.2: t = coarse*T - fine*tau + C). The LUT here
gives the bin centre measured from the start of the lowest code, plus
``base_ps`` (default: the mean width, which makes a uniform line give the
textbook (k + 0.5) * tau).
"""

from __future__ import annotations

import bisect
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Sequence, Tuple

FINE_VALID = 1 << 15
FINE_POL = 1 << 14
FINE_GLITCH = 1 << 13
FINE_NOFINE = 1 << 12
FINE_MASK = 0x1FF


def decode_fine_word(w: int) -> dict:
    """Split a 16-bit TDCF / LAST_F word (spec 6.2)."""
    return {
        "valid": bool(w & FINE_VALID),
        "pol": 1 if w & FINE_POL else 0,
        "glitch": bool(w & FINE_GLITCH),
        "nofine": bool(w & FINE_NOFINE),
        "fine": w & FINE_MASK,
    }


def histogram(codes: Iterable[int], ncodes: int = 512) -> List[int]:
    h = [0] * ncodes
    for c in codes:
        if not 0 <= c < ncodes:
            raise ValueError(f"code {c} outside 0..{ncodes - 1}")
        h[c] += 1
    return h


def widths_from_histogram(counts: Sequence[int], period_ps: float) -> List[float]:
    """Per-code bin width in ps: T * count_k / N."""
    n = sum(counts)
    if n == 0:
        raise ValueError("empty histogram")
    return [period_ps * c / n for c in counts]


def nominal_lut(tau_ps: float, ncodes: int = 512) -> List[float]:
    """Uncalibrated LUT: bin centre (k + 0.5) * tau."""
    return [(k + 0.5) * tau_ps for k in range(ncodes)]


@dataclass
class DensityCalibration:
    """Result of a code-density calibration.

    widths_ps[k]  bin width of code k (0 for codes never seen)
    lo, hi        lowest / highest code seen
    lut_ps[k]     Delta (edge to sampling clock edge) at the centre of bin k
    """

    widths_ps: List[float]
    period_ps: float
    nsamples: int
    base_ps: Optional[float] = None
    lo: int = field(init=False)
    hi: int = field(init=False)
    lut_ps: List[float] = field(init=False)

    def __post_init__(self):
        used = [k for k, w in enumerate(self.widths_ps) if w > 0]
        if not used:
            raise ValueError("no codes")
        self.lo, self.hi = used[0], used[-1]
        if self.base_ps is None:
            self.base_ps = self.mean_width_ps
        lut = [0.0] * len(self.widths_ps)
        edge = self.base_ps
        for k in range(self.lo, len(self.widths_ps)):
            lut[k] = edge + self.widths_ps[k] / 2
            edge += self.widths_ps[k]
        for k in range(self.lo):
            lut[k] = self.base_ps - (self.lo - k) * self.mean_width_ps
        self.lut_ps = lut

    # ---- construction ------------------------------------------------------
    @classmethod
    def from_codes(cls, codes: Iterable[int], period_ps: float, ncodes: int = 512,
                   base_ps: Optional[float] = None) -> "DensityCalibration":
        h = histogram(codes, ncodes)
        return cls(widths_from_histogram(h, period_ps), period_ps, sum(h), base_ps)

    @classmethod
    def from_fine_words(cls, words: Iterable[int], period_ps: float,
                        base_ps: Optional[float] = None) -> "DensityCalibration":
        """Use valid, non-glitch, non-nofine edge words only."""
        codes = []
        for w in words:
            f = decode_fine_word(w)
            if f["valid"] and not f["glitch"] and not f["nofine"]:
                codes.append(f["fine"])
        return cls.from_codes(codes, period_ps, base_ps=base_ps)

    # ---- figures of merit -----------------------------------------------------
    @property
    def ncodes_used(self) -> int:
        return self.hi - self.lo + 1

    @property
    def mean_width_ps(self) -> float:
        """Mean bin width over the full codes (the top code is usually partial)."""
        full = self.widths_ps[self.lo:self.hi]  # exclude the partial top code
        if not full:
            return self.widths_ps[self.lo]
        return sum(full) / len(full)

    @property
    def taps_per_period(self) -> float:
        return self.period_ps / self.mean_width_ps

    def dnl(self) -> List[float]:
        """DNL in LSB for codes lo..hi-1 (top code excluded, it is partial)."""
        m = self.mean_width_ps
        return [w / m - 1.0 for w in self.widths_ps[self.lo:self.hi]]

    def inl(self) -> List[float]:
        """INL in LSB at the upper edge of codes lo..hi-1 vs. a uniform line."""
        m = self.mean_width_ps
        out, acc = [], 0.0
        for i, w in enumerate(self.widths_ps[self.lo:self.hi]):
            acc += w
            out.append((acc - (i + 1) * m) / m)
        return out

    # ---- conversion --------------------------------------------------------
    def fine_to_ps(self, fine: int) -> float:
        return self.lut_ps[fine]

    def timestamp_ps(self, coarse: int, fine: int, c_ps: float = 0.0,
                     coarse_wrap: int = 1 << 16, unwrap_base: Optional[int] = None) -> float:
        """Edge time t = coarse * T - LUT[fine] + C (spec 6.2 with LUT for fine*tau).

        ``unwrap_base``: absolute cycle count near the event; coarse is then
        unwrapped to the nearest value congruent mod ``coarse_wrap``."""
        c = coarse
        if unwrap_base is not None:
            c = unwrap_base + ((coarse - unwrap_base + coarse_wrap // 2) % coarse_wrap) \
                - coarse_wrap // 2
        return c * self.period_ps - self.lut_ps[fine] + c_ps


# ---------------------------------------------------------------------------
# Synthetic line model (used by the tests and handy for what-if studies)
# ---------------------------------------------------------------------------
def cumulative(delays_ps: Sequence[float]) -> List[float]:
    """D_i = d_0 + ... + d_i."""
    out, acc = [], 0.0
    for d in delays_ps:
        acc += d
        out.append(acc)
    return out


def fine_code(delta_ps: float, cum_ps: Sequence[float]) -> int:
    """Number of taps with D_i <= delta (the fine code before windowing)."""
    return bisect.bisect_right(cum_ps, delta_ps)


def true_widths(delays_ps: Sequence[float], period_ps: float) -> Tuple[List[float], int, int]:
    """Exact bin widths of the codes for Delta uniform in [d_0, d_0 + T).
    Returns (widths per code, lowest code, highest code)."""
    cum = cumulative(delays_ps)
    lo_d, hi_d = cum[0], cum[0] + period_ps
    widths = [0.0] * (len(delays_ps) + 1)
    lo, hi = fine_code(lo_d, cum), fine_code(hi_d - 1e-9, cum)
    for k in range(lo, hi + 1):
        a = cum[k - 1] if k >= 1 else 0.0
        b = cum[k] if k < len(cum) else float("inf")
        widths[k] = max(0.0, min(b, hi_d) - max(a, lo_d))
    return widths, lo, hi
