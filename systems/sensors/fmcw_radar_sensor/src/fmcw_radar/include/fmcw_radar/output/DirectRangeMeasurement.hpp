#pragma once

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/output/IMeasurementModel.hpp"

namespace fmcw_radar {

/*
 * V0 baseline measurement formation (spec BIN-1..BIN-3).
 *
 *     b       = floor(R / dR)
 *     P_i     = w_i * received power of ray i
 *     I_{k,b} = sum_i P_i   (accumulation = "sum")
 *             = max_i P_i   (accumulation = "max")
 *
 * No range PSF and no phase: each return lands in exactly one bin.
 */
class DirectRangeMeasurement final : public IMeasurementModel {
public:
    explicit DirectRangeMeasurement(const FmcwRadarConfig& config);

    void process(
        AzimuthProfile& profile,
        const std::vector<RangeContribution>& contributions) const override;

private:
    enum class Accumulation { Sum, Max };

    double rangeBinSizeM_;
    double maxRangeM_;
    Accumulation accumulation_;
};

}  // namespace fmcw_radar
