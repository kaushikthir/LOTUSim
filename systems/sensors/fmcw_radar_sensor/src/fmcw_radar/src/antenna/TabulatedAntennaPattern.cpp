#include <algorithm>
#include <cmath>
#include <fmcw_radar/antenna/TabulatedAntennaPattern.hpp>
#include <stdexcept>

namespace fmcw_radar {

namespace {

constexpr double PI = 3.14159265358979323846;

}  // namespace

TabulatedAntennaPattern::TabulatedAntennaPattern(Table azimuthDb, Table elevationDb)
    : azimuthDb_(std::move(azimuthDb))
    , elevationDb_(std::move(elevationDb))
{
    for (const Table* table : {&azimuthDb_, &elevationDb_}) {
        if (table->empty() || table->front().first != 0.0) {
            throw std::invalid_argument("Antenna table must start at 0 deg");
        }

        if (!std::is_sorted(table->begin(), table->end())) {
            throw std::invalid_argument("Antenna table angles must be increasing");
        }
    }
}

TabulatedAntennaPattern TabulatedAntennaPattern::mas10Estimated()
{
    /*
     * Azimuth cut (phi = 0). Main lobe follows sinc^2 scaled to the
     * measured 1.9 deg 3 dB width down to the -29 dB sidelobe level;
     * beyond that, the sidelobe envelope read from the plot.
     */
    Table azimuth{
        {0.0, 0.0},
        {0.5, -0.8},
        {0.95, -3.0},
        {1.3, -6.1},
        {1.6, -10.3},
        {1.9, -17.9},
        {2.1, -29.0},
        {3.0, -30.0},
        {6.0, -32.0},
        {20.0, -32.0},
        {50.0, -29.0},
        {90.0, -45.0},
        {180.0, -40.0},
    };

    /*
     * Elevation cut (phi = 90). Main lobe follows sinc^2 scaled to the
     * measured 15.7 deg 3 dB width (null near 18 deg, as plotted);
     * sidelobes and nulls read from the plot.
     */
    Table elevation{
        {0.0, 0.0},
        {4.0, -0.7},
        {6.0, -1.7},
        {7.85, -3.0},
        {10.0, -5.2},
        {12.0, -7.9},
        {15.0, -14.7},
        {17.5, -27.0},
        {25.0, -11.6},
        {37.0, -27.4},
        {48.0, -16.5},
        {65.0, -30.7},
        {82.0, -23.7},
        {120.0, -30.0},
        {180.0, -40.0},
    };

    return {std::move(azimuth), std::move(elevation)};
}

double TabulatedAntennaPattern::interpolateDb(const Table& table, double angleDeg)
{
    const double a = std::abs(angleDeg);

    if (a >= table.back().first) {
        return table.back().second;
    }

    const auto upper = std::upper_bound(
        table.begin(),
        table.end(),
        a,
        [](double value, const std::pair<double, double>& entry) {
            return value < entry.first;
        });

    const auto lower = upper - 1;
    const double t = (a - lower->first) / (upper->first - lower->first);

    return lower->second + t * (upper->second - lower->second);
}

double TabulatedAntennaPattern::powerGain(
    double azimuthOffsetRad,
    double elevationOffsetRad) const
{
    const double dB = interpolateDb(azimuthDb_, azimuthOffsetRad * 180.0 / PI) +
                      interpolateDb(elevationDb_, elevationOffsetRad * 180.0 / PI);

    return std::pow(10.0, dB / 10.0);
}

}  // namespace fmcw_radar
