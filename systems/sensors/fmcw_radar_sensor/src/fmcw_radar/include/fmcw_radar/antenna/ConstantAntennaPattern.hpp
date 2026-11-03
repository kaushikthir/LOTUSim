#pragma once

#include "fmcw_radar/antenna/IAntennaPattern.hpp"

namespace fmcw_radar {

/*
 * Baseline constant-gain antenna (spec V0, PWR-1).
 *
 * Every ray inside the sampled beam sees the full boresight gain G;
 * the beam extent is set only by the sampling window. Beam shaping
 * is the antenna extension (EXT-ANT, e.g. "mas10_estimated").
 */
class ConstantAntennaPattern final : public IAntennaPattern {
public:
    double powerGain(double azimuthOffsetRad, double elevationOffsetRad)
        const override
    {
        (void)azimuthOffsetRad;
        (void)elevationOffsetRad;
        return 1.0;
    }
};

}  // namespace fmcw_radar
