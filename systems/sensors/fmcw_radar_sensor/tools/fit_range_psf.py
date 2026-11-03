"""
Measured MAS10 range response (PSF) for EXT-PSF "mas10_measured".

    python3 fit_range_psf.py RECORDING.colraw [RECORDING ...]

Takes the median peak-normalised range profile of isolated strong
returns (see point_response.py), averages the near and far sides
(symmetric kernel), drops offsets where it reaches the background
(below FLOOR_DB, so background is not baked into the kernel) and
prints the one-sided table in dB for MeasuredRangePsf.cpp.
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import point_response  # noqa: E402

FLOOR_DB = -35.0
point_response.RANGE_HALF = 64


def main():
    _, profiles, info = point_response.real_profiles(sys.argv[1:])
    half = point_response.RANGE_HALF
    median = np.median(profiles, axis=0)
    one_sided = 0.5 * (median[half:] + median[half::-1])
    print(f"{len(info)} targets, ranges {min(i[2] for i in info):.0f}-"
          f"{max(i[2] for i in info):.0f} m")
    print("offset  near   far   sym")
    for k in range(0, half + 1, 2 if half > 20 else 1):
        print(f"{k:5d} {median[half - k]:6.1f} {median[half + k]:6.1f} {one_sided[k]:6.1f}")

    end = int(np.argmax(one_sided < FLOOR_DB)) if (one_sided < FLOOR_DB).any() else half + 1
    table = one_sided[:end]
    linear = 10 ** (table / 10)
    total = linear[0] + 2 * linear[1:].sum()
    print(f"\nkernel to +-{end - 1} bins; peak share after normalisation "
          f"{10 * np.log10(1 / total):.2f} dB")
    print("C++ table (dB at offsets 0, 1, 2, ... bins):")
    print(", ".join(f"{v:.1f}" for v in table))


if __name__ == "__main__":
    main()
