#pragma once

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/FmcwRadarPrimitives.hpp"

namespace fmcw_radar {

/*
 * Creates empty azimuth profiles with N_R = ceil(max_range / dR) bins.
 */
class RangeBinner {
public:
    explicit RangeBinner(const FmcwRadarConfig& config);

    AzimuthProfile makeProfile(double azimuthRad, double timestampSeconds)
        const;

    std::size_t binCount() const;

private:
    std::size_t binCount_;
};

}  // namespace fmcw_radar
