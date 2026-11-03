#pragma once

#include <cstdint>
#include <vector>

#include "fmcw_radar/FmcwRadarConfig.hpp"

namespace fmcw_radar {

/*
 * Maps linear power [W] to 8-bit dB counts (spec OUT-3), as the MAS10
 * reports intensity:
 *
 *     count = clamp(round((10 log10(P) - db_offset) / db_per_count), 0, 255)
 *
 * Zero or negative power maps to count 0.
 */
class IntensityMapping {
public:
    explicit IntensityMapping(const IntensityMappingConfig& config);

    std::uint8_t toCount(double powerW) const;

    void toCounts(const std::vector<double>& powersW, std::vector<std::uint8_t>& counts)
        const;

    // dB re 1 W represented by a count.
    double countToDb(std::uint8_t count) const;

private:
    double dbPerCount_;
    double dbOffset_;
};

}  // namespace fmcw_radar
