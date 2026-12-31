# SPDX-License-Identifier: Apache-2.0
"""Host-side TDC calibration for Vernier (docs/spec.md section 6, docs/plan.md 3.3).

period   taps per clock period from a SRC=5 (clk/2) snapshot.
density  code-density calibration (per-tap width, DNL/INL, fine->ps LUT,
         (coarse, fine) -> time).

Pure Python (no numpy) so it also runs on small hosts.
"""

from .density import (DensityCalibration, decode_fine_word, histogram, nominal_lut,
                      widths_from_histogram)
from .period import bubble_filter, taps_per_period, transitions

__all__ = [
    "DensityCalibration",
    "decode_fine_word",
    "histogram",
    "nominal_lut",
    "widths_from_histogram",
    "bubble_filter",
    "taps_per_period",
    "transitions",
]
