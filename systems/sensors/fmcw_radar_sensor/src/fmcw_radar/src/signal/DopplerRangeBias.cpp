#include <cmath>
#include <fmcw_radar/signal/DopplerRangeBias.hpp>
#include <stdexcept>

namespace fmcw_radar {

DopplerRangeBias::DopplerRangeBias(const FmcwRadarConfig& config)
{
    const DopplerConfig& doppler = config.doppler;

    if (!(doppler.chirpDurationS > 0.0) || !(doppler.bandwidthHz > 0.0)) {
        throw std::invalid_argument(
            "doppler chirp_duration_s and bandwidth_hz must be positive");
    }

    const double slopeHzPerS = doppler.bandwidthHz / doppler.chirpDurationS;

    /*
     * f_D = -2 f_c v_r / c; up-chirp beat shift -f_D moves the target
     * by dR = -c f_D / (2 S) = f_c v_r / S.
     */
    double sign = 0.0;

    if (doppler.sweep == "up") {
        sign = 1.0;
    } else if (doppler.sweep == "down") {
        sign = -1.0;
    } else if (doppler.sweep != "triangle") {
        throw std::invalid_argument("Unsupported doppler sweep: " + doppler.sweep);
    }

    metresPerMps_ = sign * config.carrierFrequencyHz / slopeHzPerS;
}

double DopplerRangeBias::offsetForRadialSpeedM(double radialSpeedMps) const
{
    return metresPerMps_ * radialSpeedMps;
}

double DopplerRangeBias::offsetM(const Vec3& velocity, const Vec3& direction) const
{
    const double length = std::sqrt(
        direction.x * direction.x + direction.y * direction.y +
        direction.z * direction.z);

    if (!(length > 0.0)) {
        return 0.0;
    }

    const double radialSpeed =
        (velocity.x * direction.x + velocity.y * direction.y +
         velocity.z * direction.z) /
        length;

    return offsetForRadialSpeedM(radialSpeed);
}

}  // namespace fmcw_radar
