#include <algorithm>
#include <cmath>
#include <fmcw_radar/output/DirectRangeMeasurement.hpp>
#include <stdexcept>

namespace fmcw_radar {

DirectRangeMeasurement::DirectRangeMeasurement(const FmcwRadarConfig& config)
    : rangeBinSizeM_(config.rangeBinSizeM)
    , maxRangeM_(config.maxRangeM)
{
    if (!(rangeBinSizeM_ > 0.0)) {
        throw std::invalid_argument("range_bin_size_m must be positive");
    }

    const std::string& rule = config.measurement.accumulation;

    if (rule == "sum") {
        accumulation_ = Accumulation::Sum;
    } else if (rule == "max") {
        accumulation_ = Accumulation::Max;
    } else {
        throw std::invalid_argument(
            "Unsupported measurement accumulation: " + rule +
            " (expected \"sum\" or \"max\")");
    }
}

void DirectRangeMeasurement::process(
    AzimuthProfile& profile,
    const std::vector<RangeContribution>& contributions) const
{
    std::fill(profile.bins.begin(), profile.bins.end(), 0.0);

    for (const RangeContribution& contribution : contributions) {
        const double powerW =
            contribution.receivedPowerW * contribution.sampleWeight;

        if (!std::isfinite(contribution.rangeM) || contribution.rangeM < 0.0 ||
            contribution.rangeM > maxRangeM_ || !std::isfinite(powerW) ||
            !(powerW > 0.0)) {
            continue;
        }

        const double binRangeM = contribution.rangeM + contribution.rangeOffsetM;

        if (!(binRangeM >= 0.0)) {
            continue;
        }

        const std::size_t bin =
            static_cast<std::size_t>(std::floor(binRangeM / rangeBinSizeM_));

        if (bin >= profile.bins.size()) {
            continue;
        }

        double& cell = profile.bins[bin];

        if (accumulation_ == Accumulation::Sum) {
            cell += powerW;
        } else {
            cell = std::max(cell, powerW);
        }
    }
}

}  // namespace fmcw_radar
