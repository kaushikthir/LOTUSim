#include <algorithm>
#include <cmath>
#include <fmcw_radar/clutter/SeaClutter.hpp>
#include <fmcw_radar/math/RadarMath.hpp>
#include <fmcw_radar/propagation/AtmosphericPropagation.hpp>
#include <limits>
#include <stdexcept>

namespace fmcw_radar {

namespace {

constexpr double kGaussianLimit = 6.0;
constexpr std::size_t kQuantileTableSize = 4097;

// Bins whose mean clutter is this far under the 8-bit floor are skipped.
constexpr double kSkipBelowFloor = 1.0e-3;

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

/*
 * Regularised lower incomplete gamma function P(a, x): series for
 * x < a + 1, continued fraction otherwise (Numerical Recipes 6.2).
 */
double regularisedLowerGamma(double a, double x)
{
    if (x <= 0.0) {
        return 0.0;
    }

    const double logPrefactor = -x + a * std::log(x) - std::lgamma(a);

    if (x < a + 1.0) {
        double term = 1.0 / a;
        double sum = term;

        for (int n = 1; n < 1000; ++n) {
            term *= x / (a + n);
            sum += term;

            if (std::abs(term) < std::abs(sum) * 1e-15) {
                break;
            }
        }

        return std::min(1.0, sum * std::exp(logPrefactor));
    }

    constexpr double tiny = 1e-300;
    double b = x + 1.0 - a;
    double c = 1.0 / tiny;
    double d = 1.0 / b;
    double h = d;

    for (int i = 1; i < 1000; ++i) {
        const double an = -i * (i - a);
        b += 2.0;
        d = an * d + b;
        d = std::abs(d) < tiny ? tiny : d;
        c = b + an / c;
        c = std::abs(c) < tiny ? tiny : c;
        d = 1.0 / d;
        const double delta = d * c;
        h *= delta;

        if (std::abs(delta - 1.0) < 1e-15) {
            break;
        }
    }

    return std::max(0.0, 1.0 - std::exp(logPrefactor) * h);
}

// x with P(a, x) = u, by bisection on log x.
double inverseRegularisedLowerGamma(double a, double u)
{
    double lo = -700.0;
    double hi = std::log(100.0 * std::max(1.0, a) + 100.0);

    // 60 halvings of a ~700 wide interval: x to ~1e-15 relative.
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);

        if (regularisedLowerGamma(a, std::exp(mid)) < u) {
            lo = mid;
        } else {
            hi = mid;
        }
    }

    return std::exp(0.5 * (lo + hi));
}

double smoothStep(double t)
{
    return t * t * (3.0 - 2.0 * t);
}

}  // namespace

SeaClutter::SeaClutter(
    const FmcwRadarConfig& config,
    const IAntennaPattern& antenna)
    : config_(config)
    , antenna_(antenna)
    , wavelengthM_(math::wavelengthM(config.carrierFrequencyHz))
    , weatherDbPerKm_(weather::attenuationDbPerKm(config))
{
    const ClutterConfig& clutter = config_.clutter;

    /*
     * Sea state -> wind speed -> average wave height, as used with the
     * GIT model in NRL/MR/5310--12-9346 Appendix A.
     */
    windSpeedMps_ = 2.15 * std::pow(clutter.seaState, 1.04);
    averageWaveHeightM_ = 4.52e-3 * std::pow(windSpeedMps_, 2.5);

    floorW_ = std::pow(10.0, config_.intensityMapping.dbOffset / 10.0);

    if (clutter.distribution == "k") {
        const double nu = clutter.kShape;
        textureQuantile_.resize(kQuantileTableSize);

        for (std::size_t i = 0; i < kQuantileTableSize; ++i) {
            const double g =
                -kGaussianLimit + 2.0 * kGaussianLimit * static_cast<double>(i) /
                                      static_cast<double>(kQuantileTableSize - 1);
            const double u = 0.5 * std::erfc(-g / std::sqrt(2.0));

            // Gamma with shape nu and scale 1 / nu: mean 1.
            textureQuantile_[i] = inverseRegularisedLowerGamma(nu, u) / nu;
        }
    }
}

double SeaClutter::sigma0Db(double grazingRad, double relativeWindRad) const
{
    if (!(grazingRad > 0.0)) {
        return -std::numeric_limits<double>::infinity();
    }

    const double lambda = wavelengthM_;
    const double hav = averageWaveHeightM_;
    const double vw = windSpeedMps_;
    const double frequencyGHz = config_.carrierFrequencyHz / 1e9;
    const double cosWind = std::abs(std::cos(relativeWindRad));

    // Interference (multipath) factor.
    const double roughness =
        (14.4 * lambda + 5.5) * grazingRad * hav / (lambda + 0.015);
    const double r4 = std::pow(roughness, 4.0);
    const double ai = r4 / (1.0 + r4);

    double sigmaHh = 0.0;
    double sigmaVv = 0.0;

    if (frequencyGHz <= 12.0) {
        const double au = std::exp(
            0.2 * cosWind * (1.0 - 2.8 * grazingRad) /
            std::pow(lambda + 0.015, 0.4));
        const double qw = 1.1 / std::pow(lambda + 0.015, 0.4);
        const double aw = std::pow(1.94 * vw / (1.0 + vw / 15.4), qw);

        sigmaHh = 10.0 * std::log10(
                             3.9e-6 * lambda * std::pow(grazingRad, 0.4) * ai *
                             au * aw);

        if (frequencyGHz >= 3.0) {
            sigmaVv = sigmaHh - 1.05 * std::log(hav + 0.015) +
                      1.09 * std::log(lambda) +
                      1.27 * std::log(grazingRad + 0.0001) + 9.70;
        } else {
            sigmaVv = sigmaHh - 1.73 * std::log(hav + 0.015) +
                      3.76 * std::log(lambda) +
                      2.46 * std::log(grazingRad + 0.0001) + 22.2;
        }
    } else {
        const double au = std::exp(
            0.25 * cosWind *
            (1.0 - 2.8 * std::sin(grazingRad) * std::pow(lambda, -0.33)));
        const double qw = 1.93 * std::pow(lambda, -0.04);
        const double aw = std::pow(1.94 * vw / (1.0 + vw / 15.4), qw);

        sigmaHh = 10.0 * std::log10(
                             5.78e-6 * std::pow(grazingRad, 0.547) * ai * au *
                             aw);

        sigmaVv = sigmaHh - 1.38 * std::log(hav) + 3.43 * std::log(lambda) +
                  1.31 * std::log(grazingRad +
                                  std::numeric_limits<double>::epsilon()) +
                  18.55;
    }

    return config_.clutter.polarisation == "V" ? sigmaVv : sigmaHh;
}

double SeaClutter::meanPowerW(
    double rangeM,
    double radarHeightM,
    double relativeWindRad) const
{
    if (!(radarHeightM > 0.0) || !(rangeM > radarHeightM)) {
        return 0.0;
    }

    const double grazing = std::asin(radarHeightM / rangeM);

    // The patch lies at elevation -psi; only the sampled beam is lit.
    if (grazing > math::degToRad(config_.verticalSampleSpanDeg)) {
        return 0.0;
    }

    const double gain = antenna_.powerGain(0.0, -grazing);

    const double area = rangeM * math::degToRad(config_.horizontalBeamwidthDeg) *
                        config_.rangeBinSizeM / std::cos(grazing);

    const double sigma0 = std::pow(
        10.0,
        (sigma0Db(grazing, relativeWindRad) + config_.clutter.sigma0OffsetDb) /
            10.0);

    const double fourPi = 4.0 * math::PI;
    const double boresightGain = config_.boresightGainLinear;

    const double powerW =
        config_.transmitPowerW * boresightGain * boresightGain * gain * gain *
        wavelengthM_ * wavelengthM_ * sigma0 * area /
        (fourPi * fourPi * fourPi * std::pow(rangeM, 4.0));

    // EXT-WEATHER: the same two-way path loss as target returns.
    if (weatherDbPerKm_ > 0.0) {
        return powerW * std::pow(10.0, -2.0 * weatherDbPerKm_ * rangeM / 1e4);
    }

    return powerW;
}

void SeaClutter::prepareForHeight(double radarHeightM, std::size_t binCount)
    const
{
    if (binMeanNoWindW_.size() == binCount &&
        std::abs(radarHeightM - preparedHeightM_) < 1e-3) {
        return;
    }

    preparedHeightM_ = radarHeightM;
    binMeanNoWindW_.assign(binCount, 0.0);
    binWindExponent_.assign(binCount, 0.0);

    /*
     * sigma0 depends on the wind direction only through
     * Au = exp(e(psi) |cos phi|), so the mean is cached crosswind and
     * the exponent e(psi) is cached separately.
     */
    for (std::size_t bin = 0; bin < binCount; ++bin) {
        const double rangeM =
            (static_cast<double>(bin) + 0.5) * config_.rangeBinSizeM;

        const double crosswind = meanPowerW(rangeM, radarHeightM, 0.5 * math::PI);

        if (!(crosswind > 0.0)) {
            continue;
        }

        binMeanNoWindW_[bin] = crosswind;
        binWindExponent_[bin] =
            std::log(meanPowerW(rangeM, radarHeightM, 0.0) / crosswind);
    }
}

double SeaClutter::nodeGaussian(std::int64_t ix, std::int64_t iy) const
{
    std::uint64_t state = config_.clutter.seed;
    state ^= static_cast<std::uint64_t>(ix) * 0x9e6c63d0676a9a99ULL;
    state ^= static_cast<std::uint64_t>(iy) * 0xd6e8feb86659fd93ULL;
    splitMix64(state);

    const double u1 = uniformOpenZero(state);
    const double u2 = uniformOpenZero(state);

    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * math::PI * u2);
}

double SeaClutter::textureFromGaussian(double gaussian) const
{
    const double position =
        (std::clamp(gaussian, -kGaussianLimit, kGaussianLimit) + kGaussianLimit) /
        (2.0 * kGaussianLimit) * static_cast<double>(kQuantileTableSize - 1);

    const std::size_t lower = std::min(
        static_cast<std::size_t>(position),
        kQuantileTableSize - 2);
    const double fraction = position - static_cast<double>(lower);

    return textureQuantile_[lower] +
           fraction * (textureQuantile_[lower + 1] - textureQuantile_[lower]);
}

void SeaClutter::apply(AzimuthProfile& profile, const ClutterContext& context)
    const
{
    const SeaGeometry& sea = context.sea;

    if (!(sea.radarHeightM > 0.0)) {
        return;
    }

    prepareForHeight(sea.radarHeightM, profile.bins.size());

    const ClutterConfig& clutter = config_.clutter;

    /*
     * Beam direction in the world: azimuth is clockwise from the bow,
     * world angles are counter-clockwise from east.
     */
    const double worldAngle = sea.worldYawRad - context.azimuthRad;
    const double directionX = std::cos(worldAngle);
    const double directionY = std::sin(worldAngle);

    const double windFromRad = math::degToRad(clutter.windFromDeg);
    const double lookBearing = 0.5 * math::PI - worldAngle;
    const double cosWind = std::abs(std::cos(lookBearing - windFromRad));

    // The texture drifts downwind (towards windFrom + 180 deg).
    const double driftAngle = 0.5 * math::PI - (windFromRad + math::PI);
    const double driftM = clutter.textureDriftMps * context.timestampSeconds;
    const double driftX = driftM * std::cos(driftAngle);
    const double driftY = driftM * std::sin(driftAngle);

    std::uint64_t state = clutter.seed ^ 0xa0761d6478bd642fULL;
    state ^= static_cast<std::uint64_t>(std::llround(context.timestampSeconds * 1e9)) *
             0xe7037ed1a0b428dbULL;
    state ^= static_cast<std::uint64_t>(context.azimuthIndex) * 0x8ebc6af09c88c6e3ULL;
    splitMix64(state);

    const bool textured = !textureQuantile_.empty();
    const double cellM = clutter.textureCellM;

    // Texture nodes of the last grid cell visited along this beam.
    std::int64_t cachedX = std::numeric_limits<std::int64_t>::min();
    std::int64_t cachedY = std::numeric_limits<std::int64_t>::min();
    double node00 = 0.0;
    double node10 = 0.0;
    double node01 = 0.0;
    double node11 = 0.0;

    for (std::size_t bin = 0; bin < profile.bins.size(); ++bin) {
        const double crosswind = binMeanNoWindW_[bin];

        if (!(crosswind > 0.0)) {
            continue;
        }

        const double meanW = crosswind * std::exp(binWindExponent_[bin] * cosWind);

        if (meanW < floorW_ * kSkipBelowFloor) {
            continue;
        }

        double texture = 1.0;

        if (textured) {
            const double rangeM =
                (static_cast<double>(bin) + 0.5) * config_.rangeBinSizeM;
            const double gridX = (sea.worldXM + rangeM * directionX - driftX) / cellM;
            const double gridY = (sea.worldYM + rangeM * directionY - driftY) / cellM;

            const auto ix = static_cast<std::int64_t>(std::floor(gridX));
            const auto iy = static_cast<std::int64_t>(std::floor(gridY));

            if (ix != cachedX || iy != cachedY) {
                cachedX = ix;
                cachedY = iy;
                node00 = nodeGaussian(ix, iy);
                node10 = nodeGaussian(ix + 1, iy);
                node01 = nodeGaussian(ix, iy + 1);
                node11 = nodeGaussian(ix + 1, iy + 1);
            }

            const double sx = smoothStep(gridX - static_cast<double>(ix));
            const double sy = smoothStep(gridY - static_cast<double>(iy));

            const double w00 = (1.0 - sx) * (1.0 - sy);
            const double w10 = sx * (1.0 - sy);
            const double w01 = (1.0 - sx) * sy;
            const double w11 = sx * sy;

            // Renormalised so the field is a unit Gaussian everywhere.
            const double gaussian =
                (w00 * node00 + w10 * node10 + w01 * node01 + w11 * node11) /
                std::sqrt(w00 * w00 + w10 * w10 + w01 * w01 + w11 * w11);

            texture = textureFromGaussian(gaussian);
        }

        const double speckle = -std::log(uniformOpenZero(state));

        profile.bins[bin] += meanW * texture * speckle;
    }
}

}  // namespace fmcw_radar
