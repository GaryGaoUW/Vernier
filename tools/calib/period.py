# SPDX-License-Identifier: Apache-2.0
"""Taps per clock period from a TDC snapshot of the clk/2 source (spec 6.3).

The clk/2 source toggles at every clock edge, so the delay line holds one
transition per clock period that has passed through it. Snapshot tap i shows
the source value from D_i before the sampling edge (D_i = delay to tap i).

  * Two or more transitions in the line: their spacing is the number of taps
    per period (the launch delay cancels).
  * Exactly one transition (the usual case: 384 taps < 2 periods for every
    tap delay >= 52 ps): its position p (number of switched taps) satisfies
    p <= (T - t_launch) / tau < p + 1; we return p + 0.5. t_launch
    is the clk/2 clock-to-output plus source-mux delay, expressed in taps by
    ``offset_taps`` (0 in RTL simulation, where those delays are zero).
"""

from __future__ import annotations

from typing import List, Optional, Sequence


def bubble_filter(bits: Sequence[int]) -> List[int]:
    """3-tap majority, ends unchanged (same rule as the RTL, spec 6.1)."""
    b = [1 if x else 0 for x in bits]
    n = len(b)
    if n < 3:
        return b
    out = [b[0]]
    for i in range(1, n - 1):
        out.append(1 if b[i - 1] + b[i] + b[i + 1] >= 2 else 0)
    out.append(b[-1])
    return out


def transitions(bits: Sequence[int], filt: bool = True, min_gap: int = 8) -> List[float]:
    """Positions of the transitions in a snapshot.

    Position p means taps < p have one value and taps >= p the other.
    After the majority filter, raw transitions closer than ``min_gap`` taps
    are clustered: a cluster with an even number of raw transitions is a
    multi-tap bubble (no net level change) and is dropped; an odd cluster is
    one real transition at the median of its raw positions.
    """
    b = bubble_filter(bits) if filt else [1 if x else 0 for x in bits]
    raw = [i for i in range(1, len(b)) if b[i] != b[i - 1]]
    out: List[float] = []
    cluster: List[int] = []
    for p in raw:
        if cluster and p - cluster[-1] >= min_gap:
            if len(cluster) % 2:
                out.append(sorted(cluster)[len(cluster) // 2])
            cluster = []
        cluster.append(p)
    if cluster and len(cluster) % 2:
        out.append(sorted(cluster)[len(cluster) // 2])
    return out


def taps_per_period(snapshot: Sequence[int], offset_taps: float = 0.0,
                    min_gap: int = 8, single: Optional[bool] = None) -> float:
    """Taps per clock period from a clk/2 snapshot (see module docstring).

    ``single``: force the single-transition method (True) or the spacing
    method (False); default: spacing if two or more transitions are present.
    Raises ValueError if the snapshot holds no transition.
    """
    tr = transitions(snapshot, min_gap=min_gap)
    if not tr:
        raise ValueError("snapshot has no transition (source not toggling, or EN=0)")
    if single is None:
        single = len(tr) < 2
    if not single:
        if len(tr) < 2:
            raise ValueError("spacing method needs two transitions in the line")
        gaps = sorted(tr[i + 1] - tr[i] for i in range(len(tr) - 1))
        return gaps[len(gaps) // 2]
    # p taps have switched, so p <= (T - t_launch)/tau < p + 1: centre of the interval.
    return tr[0] + 0.5 + offset_taps
