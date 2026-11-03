"""
Measured vs modelled point-target response of the MAS10.

    python3 point_response.py OUTPUT_DIR RECORDING.colraw [RECORDING ...]

Real side: strong, isolated returns (local maxima at least MIN_PEAK_DB
above the per-range background, nothing comparable nearby) are cut out
around their peak cell. The azimuth profile (max over +-1 range bin) and
the range profile through the peak azimuth are normalised to the peak
(dB) and their median over all targets is taken.

Model side: a point target at a random position within its cell, seen
through
    azimuth   two-way antenna power g^2 (box = V0 "constant", or the
              mas10_estimated table), optionally smeared by the 0.9 deg
              rotation during one azimuth (dwell)
    range     one bin (V0), or the Hann |W|^2 response used by EXT-PSF,
              optionally widened by a factor (lower effective bandwidth)
and the same peak-normalised median is taken, so both sides suffer the
same 0.9 deg / 0.155 m quantisation.
"""

import math
import os
import sys

import numpy as np
from scipy import ndimage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import colraw  # noqa: E402

DB_PER_COUNT = 0.5
MIN_PEAK_DB = 35.0
AZ_HALF = 6
RANGE_HALF = 40

# mas10_estimated azimuth cut, one-way dB (TabulatedAntennaPattern.cpp).
MAS10_AZIMUTH_DB = [
    (0.0, 0.0), (0.5, -0.8), (0.95, -3.0), (1.3, -6.1), (1.6, -10.3),
    (1.9, -17.9), (2.1, -29.0), (3.0, -30.0), (6.0, -32.0), (20.0, -32.0),
]


def real_profiles(paths, max_rotations=240):
    azimuth_profiles, range_profiles, info = [], [], []
    for path in paths:
        for rotation, (cfg, t, image, filled) in enumerate(
                colraw.rotations(path, max_rotations=max_rotations)):
            n = cfg.azimuth_samples
            excess = (image.astype(float) -
                      np.median(image[filled].astype(float), axis=0)[None, :]) * DB_PER_COUNT
            excess[~filled] = -np.inf
            excess[:, : int(15.0 / cfg.bin_size_m)] = -np.inf  # near-range spokes

            # Local maxima above threshold.
            local = ndimage.maximum_filter(excess, size=(2 * AZ_HALF + 1, 2 * RANGE_HALF + 1),
                                           mode="wrap")
            peaks = np.argwhere((excess == local) & (excess >= MIN_PEAK_DB))
            for az, b in peaks:
                if b < RANGE_HALF + 1 or b >= image.shape[1] - RANGE_HALF - 1:
                    continue
                rows = [(az + d) % n for d in range(-AZ_HALF, AZ_HALF + 1)]
                if not filled[rows].all():
                    continue
                peak = excess[az, b]
                az_profile = np.array([excess[r, b - 1: b + 2].max() for r in rows]) - peak
                rng_profile = excess[az, b - RANGE_HALF: b + RANGE_HALF + 1] - peak

                # Isolation: nothing within 10 dB of the peak outside the
                # central +-2 cells / +-6 bins.
                if (np.delete(az_profile, range(AZ_HALF - 2, AZ_HALF + 3)) > -10).any():
                    continue
                if (np.delete(rng_profile, range(RANGE_HALF - 6, RANGE_HALF + 7)) > -10).any():
                    continue

                azimuth_profiles.append(az_profile)
                range_profiles.append(rng_profile)
                info.append((os.path.basename(path)[:12], rotation, b * cfg.bin_size_m,
                             az * 360.0 / n, peak))
    return np.array(azimuth_profiles), np.array(range_profiles), info


def table_db(table, angle_deg):
    angles = np.array([a for a, _ in table])
    values = np.array([v for _, v in table])
    return np.interp(np.abs(angle_deg), angles, values, right=values[-1])


def model_azimuth(kind, dwell, step_deg=0.9, samples=4000, seed=1):
    rng = np.random.default_rng(seed)
    cells = np.arange(-AZ_HALF, AZ_HALF + 1) * step_deg
    profiles = []
    for u in rng.uniform(-0.5, 0.5, samples) * step_deg:
        offsets = cells - u
        if dwell:
            sub = np.linspace(-0.5, 0.5, 21) * step_deg
            angles = offsets[:, None] + sub[None, :]
        else:
            angles = offsets[:, None]
        if kind == "box":
            gain = (np.abs(angles) <= 0.9).astype(float)
        else:
            gain = 10 ** (table_db(MAS10_AZIMUTH_DB, angles) / 10)
        power = (gain ** 2).mean(axis=1)  # two-way
        with np.errstate(divide="ignore"):
            db = 10 * np.log10(power)
        profiles.append(db - db.max())
    # Re-centre on the peak cell like the measured profiles.
    centred = []
    for p in profiles:
        shift = AZ_HALF - int(np.argmax(p))
        centred.append(np.roll(p, shift))
    return np.median(np.array(centred), axis=0)


def hann_response_db(x, widen=1.0):
    """|W(x)|^2 of a periodic Hann window, x in bins (large-N form)."""
    x = np.asarray(x, dtype=float) / widen

    def dirichlet(y):
        return np.sinc(y)

    w = 0.5 * dirichlet(x) + 0.25 * dirichlet(x - 1) + 0.25 * dirichlet(x + 1)
    with np.errstate(divide="ignore"):
        return 20 * np.log10(np.abs(w) + 1e-30)


def model_range(kind, widen=1.0, samples=4000, seed=2):
    rng = np.random.default_rng(seed)
    bins = np.arange(-RANGE_HALF, RANGE_HALF + 1)
    profiles = []
    for u in rng.uniform(-0.5, 0.5, samples):
        if kind == "single":
            p = np.full(len(bins), -np.inf)
            p[RANGE_HALF] = 0.0
        else:
            p = hann_response_db(bins - u, widen)
        p = p - p.max()
        profiles.append(np.roll(p, RANGE_HALF - int(np.argmax(p))))
    return np.median(np.array(profiles), axis=0)


def widths(profile, centre, step):
    out = []
    for drop in (3.0, 10.0, 20.0):
        left = centre
        while left > 0 and profile[left - 1] >= -drop:
            left -= 1
        right = centre
        while right < len(profile) - 1 and profile[right + 1] >= -drop:
            right += 1
        out.append((right - left + 1) * step)
    return out


def main():
    output = sys.argv[1]
    paths = sys.argv[2:]
    os.makedirs(output, exist_ok=True)

    az, rg, info = real_profiles(paths)
    print(f"{len(info)} isolated targets >= {MIN_PEAK_DB:.0f} dB above background")
    ranges = np.array([i[2] for i in info])
    print("  ranges: min %.0f  median %.0f  max %.0f m" % (ranges.min(), np.median(ranges), ranges.max()))
    print("  by file:", {f: sum(1 for i in info if i[0] == f) for f in {i[0] for i in info}})

    real_az = np.median(az, axis=0)
    real_rg = np.median(rg, axis=0)

    models_az = {
        "V0 box beam": model_azimuth("box", dwell=False),
        "V0 box + dwell": model_azimuth("box", dwell=True),
        "EXT-ANT table": model_azimuth("table", dwell=False),
        "EXT-ANT table + dwell": model_azimuth("table", dwell=True),
    }
    models_rg = {"V0 one bin": model_range("single")}
    for widen in (1.0, 1.5, 2.0, 2.5, 3.0):
        models_rg[f"Hann x{widen:g}"] = model_range("hann", widen)

    step_az = 0.9
    print("\nAZIMUTH profile (dB vs peak), cells -3..+3 of 0.9 deg, and full widths -3/-10/-20 dB")
    def row(name, p, step, centre):
        mid = p[centre - 3: centre + 4]
        w = widths(p, centre, step)
        cells = " ".join(f"{v:6.1f}" if np.isfinite(v) else "   -inf" for v in mid)
        print(f"  {name:22s} {cells}   | {w[0]:4.1f} {w[1]:4.1f} {w[2]:4.1f}")
    row("REAL MAS10", real_az, step_az, AZ_HALF)
    for name, p in models_az.items():
        row(name, p, step_az, AZ_HALF)

    print("\nRANGE profile (dB vs peak), bins -3..+3 of 0.155 m, and full widths -3/-10/-20 dB [m]")
    row("REAL MAS10", real_rg, 0.1551, RANGE_HALF)
    for name, p in models_rg.items():
        row(name, p, 0.1551, RANGE_HALF)

    # Sidelobe level of the real range profile beyond the main lobe.
    far = np.r_[real_rg[: RANGE_HALF - 8], real_rg[RANGE_HALF + 9:]]
    print(f"\n  real range response beyond +-8 bins: median {np.median(far):.1f} dB, "
          f"max {far.max():.1f} dB")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(15, 6))
    x_az = np.arange(-AZ_HALF, AZ_HALF + 1) * step_az
    for p in az[:: max(1, len(az) // 150)]:
        axes[0].plot(x_az, p, color="0.85", lw=0.5)
    axes[0].plot(x_az, real_az, "k-o", lw=2, label="real MAS10 (median)")
    for name, p in models_az.items():
        axes[0].plot(x_az, np.maximum(p, -60), "--", label=name)
    axes[0].set(xlabel="azimuth from peak [deg]", ylabel="dB vs peak", ylim=(-45, 3),
                title="Azimuth response")
    axes[0].legend()

    x_rg = np.arange(-RANGE_HALF, RANGE_HALF + 1) * 0.1551
    for p in rg[:: max(1, len(rg) // 150)]:
        axes[1].plot(x_rg, p, color="0.85", lw=0.5)
    axes[1].plot(x_rg, real_rg, "k-", lw=2, label="real MAS10 (median)")
    for name, p in models_rg.items():
        axes[1].plot(x_rg, np.maximum(p, -60), "--", label=name)
    axes[1].set(xlabel="range from peak [m]", ylabel="dB vs peak", ylim=(-45, 3),
                xlim=(-4, 4), title="Range response")
    axes[1].legend()
    fig.tight_layout()
    fig.savefig(os.path.join(output, "point_response.png"), dpi=80)


if __name__ == "__main__":
    main()
