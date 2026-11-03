#include <cmath>
#include <fmcw_radar/math/RadarMath.hpp>
#include <fmcw_radar/propagation/AtmosphericPropagation.hpp>
#include <stdexcept>

namespace fmcw_radar {

AtmosphericPropagation::AtmosphericPropagation(double attenuationDbPerKm)
    : attenuationDbPerKm_(attenuationDbPerKm)
{
    if (!(attenuationDbPerKm_ >= 0.0) || !std::isfinite(attenuationDbPerKm_)) {
        throw std::invalid_argument("Weather attenuation must not be negative");
    }
}

double AtmosphericPropagation::oneWayFactor(double distanceM, double frequencyHz)
    const
{
    (void)frequencyHz;

    if (distanceM <= 0.0) {
        return 0.0;
    }

    return std::pow(10.0, -attenuationDbPerKm_ * (distanceM / 1000.0) / 10.0) /
           (4.0 * math::PI * distanceM * distanceM);
}

namespace weather {

double rainDbPerKm(double rateMmH, double k, double alpha)
{
    return rateMmH > 0.0 ? k * std::pow(rateMmH, alpha) : 0.0;
}

double fogCoefficient(double frequencyHz, double temperatureC)
{
    /*
     * ITU-R P.840 eqs. 2-10: complex permittivity of water from a
     * double-Debye model, then K_l = 0.819 f / (eps'' (1 + eta^2)).
     */
    const double f = frequencyHz / 1e9;
    const double theta = 300.0 / (temperatureC + 273.15);

    const double eps0 = 77.66 + 103.3 * (theta - 1.0);
    const double eps1 = 0.0671 * eps0;
    const double eps2 = 3.52;

    const double fp = 20.20 - 146.0 * (theta - 1.0) +
                      316.0 * (theta - 1.0) * (theta - 1.0);
    const double fs = 39.8 * fp;

    const double rp = f / fp;
    const double rs = f / fs;

    const double epsImag = f * (eps0 - eps1) / (fp * (1.0 + rp * rp)) +
                           f * (eps1 - eps2) / (fs * (1.0 + rs * rs));
    const double epsReal = (eps0 - eps1) / (1.0 + rp * rp) +
                           (eps1 - eps2) / (1.0 + rs * rs) + eps2;

    const double eta = (2.0 + epsReal) / epsImag;

    return 0.819 * f / (epsImag * (1.0 + eta * eta));
}

double attenuationDbPerKm(const FmcwRadarConfig& config)
{
    const WeatherConfig& w = config.weather;

    if (!w.enabled) {
        return 0.0;
    }

    double fog = 0.0;
    if (w.fogLiquidWaterGM3 > 0.0) {
        fog = fogCoefficient(config.carrierFrequencyHz, w.fogTemperatureC) *
              w.fogLiquidWaterGM3;
    }

    return w.gasDbPerKm + rainDbPerKm(w.rainRateMmH, w.rainK, w.rainAlpha) + fog;
}

}  // namespace weather

}  // namespace fmcw_radar
