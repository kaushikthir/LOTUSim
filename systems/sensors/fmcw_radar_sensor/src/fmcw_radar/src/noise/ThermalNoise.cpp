#include <cmath>
#include <fmcw_radar/noise/ThermalNoise.hpp>
#include <stdexcept>

namespace fmcw_radar {

namespace {

std::uint64_t splitMix64(std::uint64_t& state)
{
    std::uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

// Uniform in (0, 1], so log() below is always finite.
double uniformOpenZero(std::uint64_t& state)
{
    return (static_cast<double>(splitMix64(state) >> 11) + 1.0) *
           (1.0 / 9007199254740992.0);
}

}  // namespace

ThermalNoise::ThermalNoise(
    double powerW,
    double temperatureOffsetDb,
    std::uint64_t seed)
    : meanPowerW_(powerW * std::pow(10.0, temperatureOffsetDb / 10.0))
    , seed_(seed)
{
    if (!(powerW > 0.0) || !std::isfinite(meanPowerW_)) {
        throw std::invalid_argument("Thermal noise power_w must be positive");
    }
}

double ThermalNoise::meanPowerW() const
{
    return meanPowerW_;
}

void ThermalNoise::apply(AzimuthProfile& profile, const NoiseContext& context)
    const
{
    std::uint64_t state = seed_;
    state ^= static_cast<std::uint64_t>(std::llround(context.timestampSeconds * 1e9)) *
             0xd1b54a32d192ed03ULL;
    state ^= static_cast<std::uint64_t>(context.azimuthIndex) * 0x8cb92ba72f3d8dd7ULL;
    splitMix64(state);

    for (double& bin : profile.bins) {
        bin += -meanPowerW_ * std::log(uniformOpenZero(state));
    }
}

}  // namespace fmcw_radar
