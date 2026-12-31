# SPDX-License-Identifier: Apache-2.0
"""Pure-Python tests of tools/calib with synthetic delay lines.

Run: .venv/bin/python -m pytest -p no:cacheprovider tools/calib/tests
"""

import math
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # tools/

from calib import DensityCalibration, bubble_filter, taps_per_period, transitions  # noqa: E402
from calib.density import cumulative, fine_code, nominal_lut, true_widths  # noqa: E402

T = 20000.0  # ps
NTAPS = 384


def line(seed, tau=82.0, spread=0.3):
    rng = random.Random(seed)
    return [tau * (1 - spread + 2 * spread * rng.random()) for _ in range(NTAPS)]


def snapshot(delays, toggles_ps):
    """Stage-1 sample of a source that toggled ``toggles_ps`` before the sample
    (sorted ascending, initial value 0 before the oldest)."""
    cum = cumulative(delays)
    bits = []
    for D in cum:
        n = sum(1 for t in toggles_ps if t >= D)  # toggles older than D reached tap
        bits.append(n % 2)
    return bits


def sample_codes(delays, n, rng):
    cum = cumulative(delays)
    return [fine_code(cum[0] + rng.random() * T, cum) for _ in range(n)]


# ---------------------------------------------------------------------------
# period
# ---------------------------------------------------------------------------
def test_bubble_filter_matches_spec():
    assert bubble_filter([1, 0, 1, 1, 0, 0, 1, 0, 0]) == [1, 1, 1, 1, 0, 0, 0, 0, 0]
    assert bubble_filter([0, 1]) == [0, 1]


@pytest.mark.parametrize("tau", [58.0, 82.0, 119.0])
def test_period_single_transition_uniform(tau):
    d = [tau] * NTAPS
    snap = snapshot(d, [T])  # clk/2 toggled one period before the sample
    tr = transitions(snap)
    assert len(tr) == 1
    est = taps_per_period(snap)
    assert abs(est - T / tau) <= 0.5 + 1e-9


def test_period_two_transitions_spacing():
    tau = 40.0  # short taps: 384 * 40 ps = 15.4 ns, use a 6 ns "period"
    d = [tau] * NTAPS
    P = 6000.0
    snap = snapshot(d, [P, 2 * P])
    assert len(transitions(snap)) == 2
    assert abs(taps_per_period(snap) - P / tau) <= 1.0


@pytest.mark.parametrize("seed", range(5))
def test_period_robust_to_bubbles(seed):
    rng = random.Random(seed)
    d = line(seed)
    snap = snapshot(d, [T])
    clean = taps_per_period(snap)
    noisy = list(snap)
    p = int(transitions(snap)[0])
    for _ in range(12):                      # isolated single-tap bubbles
        i = rng.randrange(2, NTAPS - 2)
        if abs(i - p) > 1:
            noisy[i] ^= 1
    q = p + 20 if p < 300 else p - 20        # 2-wide bubble away from the edge
    noisy[q] ^= 1
    noisy[q + 1] ^= 1
    noisy[p] ^= 1                            # bubble right at the edge: shifts by <= 1
    assert abs(taps_per_period(noisy) - clean) <= 1.0
    assert clean == fine_code(T, cumulative(d)) + 0.5


def test_period_no_transition_raises():
    with pytest.raises(ValueError):
        taps_per_period([0] * NTAPS)


# ---------------------------------------------------------------------------
# density
# ---------------------------------------------------------------------------
def test_true_widths_tile_one_period():
    d = line(1)
    w, lo, hi = true_widths(d, T)
    assert lo == 1
    assert abs(sum(w) - T) < 1e-6
    assert all(abs(w[k] - d[k]) < 1e-9 for k in range(lo, hi))


@pytest.mark.parametrize("seed", range(3))
def test_density_converges(seed):
    """Width error shrinks like 1/sqrt(N) and stays within 4 sigma of the
    binomial expectation; the LUT (cumulative) error shrinks too and stays
    within 4 sigma of T*sqrt(p(1-p)/N) <= T*0.5/sqrt(N)."""
    rng = random.Random(100 + seed)
    d = line(seed)
    w_true, lo, hi = true_widths(d, T)
    cum = cumulative(d)
    rms, inl_max = [], []
    for n in (1000, 10000, 100000):
        cal = DensityCalibration.from_codes(sample_codes(d, n, rng), T)
        assert cal.lo == lo and cal.hi in (hi - 1, hi)
        err = [cal.widths_ps[k] - w_true[k] for k in range(lo, hi)]
        r = math.sqrt(sum(e * e for e in err) / len(err))
        sigma = math.sqrt(sum(w_true[k] / T * (1 - w_true[k] / T) for k in range(lo, hi))
                          / (hi - lo) / n) * T
        assert r < 4 * sigma, f"N={n}: rms {r:.2f} ps vs sigma {sigma:.2f} ps"
        # LUT bin centre vs. truth (base_ps = true d_0 so only the fit is tested)
        cal2 = DensityCalibration(cal.widths_ps, T, cal.nsamples, base_ps=cum[0])
        lut_err = max(abs(cal2.lut_ps[k] - (cum[k - 1] + d[k] / 2)) for k in range(lo, hi))
        # bin edges are cumulative counts: sigma <= T * 0.5 / sqrt(N) (mid-line)
        assert lut_err < 4 * 0.5 * T / math.sqrt(n), f"N={n}: LUT error {lut_err:.1f} ps"
        inl_max.append(lut_err)
        rms.append(r)
    assert rms[0] > rms[1] > rms[2]
    assert inl_max[0] > inl_max[2]
    assert rms[2] < 6        # ps per bin, 1e5 samples


def test_dnl_inl_uniform_line_zero():
    tau = 82.0
    d = [tau] * NTAPS
    w, lo, hi = true_widths(d, T)
    cal = DensityCalibration(w, T, 1)
    assert cal.lo == 1 and abs(cal.mean_width_ps - tau) < 1e-9
    assert max(abs(x) for x in cal.dnl()) < 1e-9
    assert max(abs(x) for x in cal.inl()) < 1e-9
    assert all(abs(cal.lut_ps[k] - nominal_lut(tau)[k]) < 1e-9 for k in range(lo, hi))
    assert abs(cal.taps_per_period - T / tau) < 1e-9


def test_timestamps_calibrated_beat_nominal():
    """Random edges -> (coarse, fine) -> time. With the LUT the error is about
    half a bin; with the nominal tau it grows with the INL of the line."""
    rng = random.Random(7)
    d = line(3, spread=0.3)
    cum = cumulative(d)
    cal = DensityCalibration.from_codes(sample_codes(d, 200000, rng), T, base_ps=cum[0])
    nom = nominal_lut(82.0)
    e_cal, e_nom = [], []
    for _ in range(2000):
        t = rng.uniform(0, 1e7)
        # first sample edge where tap 0 has switched: n*T >= t + d_0
        n = math.ceil((t + cum[0]) / T)
        delta = n * T - t
        k = fine_code(delta, cum)
        est = cal.timestamp_ps(n % 65536, k, unwrap_base=n)
        e_cal.append(abs(est - t))
        e_nom.append(abs(n * T - nom[k] - t))
    # half a bin plus 4 sigma of the cumulative-count error (T * 0.5 / sqrt(N))
    assert max(e_cal) < max(d) / 2 + 4 * 0.5 * T / math.sqrt(200000)
    assert max(e_nom) > 3 * max(e_cal)


def test_from_fine_words_filters_flags():
    words = [0x8000 | 5, 0x8000 | 0x2000 | 9, 0x8000 | 0x1000, 0x0000 | 7, 0x8000 | 0x4000 | 6]
    cal = DensityCalibration.from_fine_words(words, T)
    assert cal.nsamples == 2 and cal.lo == 5 and cal.hi == 6
