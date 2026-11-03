#pragma once

#include <utility>
#include <vector>

#include "fmcw_radar/antenna/IAntennaPattern.hpp"

namespace fmcw_radar {

/*
 * Separable antenna pattern from two principal-plane cuts:
 *
 *     g(az, el) = 10^((A(az) + E(el)) / 10)
 *
 * A and E are tables of {angle_deg, gain_dB relative to boresight},
 * symmetric about 0 and linearly interpolated in dB. Angles beyond the
 * last entry use the last entry's value.
 */
class TabulatedAntennaPattern final : public IAntennaPattern {
public:
    using Table = std::vector<std::pair<double, double>>;

    TabulatedAntennaPattern(Table azimuthDb, Table elevationDb);

    /*
     * Navtech MAS10 at 76.5 GHz, estimated from CST far-field cuts
     * (azimuth: 1.9 deg 3 dB width, -29 dB sidelobes;
     *  elevation: 15.7 deg 3 dB width, -11.6 dB first sidelobe).
     * Values were read off plots, so treat them as approximate.
     */
    static TabulatedAntennaPattern mas10Estimated();

    double powerGain(double azimuthOffsetRad, double elevationOffsetRad)
        const override;

private:
    static double interpolateDb(const Table& table, double angleDeg);

    Table azimuthDb_;
    Table elevationDb_;
};

}  // namespace fmcw_radar
