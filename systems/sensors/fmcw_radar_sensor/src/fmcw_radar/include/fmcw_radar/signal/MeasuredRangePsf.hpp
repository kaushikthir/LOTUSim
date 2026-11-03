#pragma once

#include <vector>

namespace fmcw_radar {

/*
 * Measured MAS10 range response (EXT-PSF "mas10_measured", lit review
 * Sec. 5.3.8 / 6.2: a measured PSF in place of an assumed window).
 *
 * One-sided power response in dB at offsets 0, 1, 2, ... range bins
 * (0.1551 m), symmetric about the target bin. Source: median
 * peak-normalised range profile of 497 isolated returns 23-989 m in the
 * MAS10 offshore windfarm recording (Run1-backside-blade_2_20241018...),
 * near and far sides averaged, cut where it meets the background
 * (-35 dB). Produced by tools/fit_range_psf.py.
 *
 * The towers also show a -28..-35 dB tail beyond 3 m on the far side
 * only; that is target structure behind the front face, not the radar,
 * and is excluded.
 */
inline std::vector<double> mas10MeasuredRangePsfDb()
{
    return {0.0, -2.0, -7.2, -9.2, -11.2, -14.5, -17.2, -19.0, -20.2, -20.9,
            -22.0, -23.5, -25.0, -24.9, -26.6, -28.8, -30.2, -31.8, -33.2,
            -34.5};
}

}  // namespace fmcw_radar
