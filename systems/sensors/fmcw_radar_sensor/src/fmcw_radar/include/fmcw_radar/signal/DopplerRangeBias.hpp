#pragma once

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/FmcwRadarPrimitives.hpp"

namespace fmcw_radar {

/*
 * EXT-DOPPLER range bias (see DopplerConfig): the range shift of a
 * return whose hit point moves at `velocity` relative to the radar,
 * seen along the ray direction `direction` (both radar frame).
 */
class DopplerRangeBias {
public:
    explicit DopplerRangeBias(const FmcwRadarConfig& config);

    // Range shift [m] for radial speed v_r [m/s] (> 0 moving away).
    double offsetForRadialSpeedM(double radialSpeedMps) const;

    double offsetM(const Vec3& velocity, const Vec3& direction) const;

    // Metres of shift per m/s of radial speed (0 for "triangle").
    double metresPerMps() const
    {
        return metresPerMps_;
    }

private:
    double metresPerMps_;
};

}  // namespace fmcw_radar
