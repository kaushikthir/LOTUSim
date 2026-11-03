#pragma once

#include <vector>

#include "fmcw_radar/FmcwRadarPrimitives.hpp"

namespace fmcw_radar {

/*
 * One ray return entering one azimuth's measurement stage.
 */
struct RangeContribution {
    double rangeM{0.0};

    double receivedPowerW{0.0};

    double sampleWeight{0.0};

    /*
     * Shift applied only when choosing the range bin (EXT-DOPPLER range
     * bias); power and carrier phase keep the true rangeM.
     */
    double rangeOffsetM{0.0};
};

/*
 * Measurement formation: turns the weighted ray returns of one
 * azimuth into the range-bin intensities of its profile.
 *
 * The profile's bins arrive sized and zeroed by RangeBinner::makeProfile.
 */
class IMeasurementModel {
public:
    virtual ~IMeasurementModel() = default;

    virtual void process(
        AzimuthProfile& profile,
        const std::vector<RangeContribution>& contributions) const = 0;
};

}  // namespace fmcw_radar
