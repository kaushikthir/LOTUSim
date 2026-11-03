#include <algorithm>
#include <cmath>
#include <fmcw_radar/output/IntensityMapping.hpp>
#include <stdexcept>

namespace fmcw_radar {

IntensityMapping::IntensityMapping(const IntensityMappingConfig& config)
    : dbPerCount_(config.dbPerCount)
    , dbOffset_(config.dbOffset)
{
    if (!(dbPerCount_ > 0.0)) {
        throw std::invalid_argument("intensity db_per_count must be positive");
    }
}

std::uint8_t IntensityMapping::toCount(double powerW) const
{
    if (!(powerW > 0.0) || !std::isfinite(powerW)) {
        return 0;
    }

    const double count =
        std::round((10.0 * std::log10(powerW) - dbOffset_) / dbPerCount_);

    return static_cast<std::uint8_t>(std::clamp(count, 0.0, 255.0));
}

void IntensityMapping::toCounts(
    const std::vector<double>& powersW,
    std::vector<std::uint8_t>& counts) const
{
    counts.resize(powersW.size());

    for (std::size_t i = 0; i < powersW.size(); ++i) {
        counts[i] = toCount(powersW[i]);
    }
}

double IntensityMapping::countToDb(std::uint8_t count) const
{
    return dbOffset_ + dbPerCount_ * static_cast<double>(count);
}

}  // namespace fmcw_radar
