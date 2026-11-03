#include <cmath>
#include <fmcw_radar/output/RangeBinner.hpp>

namespace fmcw_radar {

RangeBinner::RangeBinner(const FmcwRadarConfig& config)
    : binCount_(static_cast<std::size_t>(
          std::ceil(config.maxRangeM / config.rangeBinSizeM)))
{
}

AzimuthProfile RangeBinner::makeProfile(
    double azimuthRad,
    double timestampSeconds) const
{
    AzimuthProfile profile;
    profile.azimuthRad = azimuthRad;
    profile.timestampSeconds = timestampSeconds;
    profile.bins.assign(binCount_, 0.0);
    return profile;
}

std::size_t RangeBinner::binCount() const
{
    return binCount_;
}

}  // namespace fmcw_radar
