#include <fmcw_radar/math/RadarMath.hpp>
#include <fmcw_radar/response/RadarReturnModel.hpp>

namespace fmcw_radar {

// calculates recieves power for that ray
RadarReturnModel::RadarReturnModel(
    const FmcwRadarConfig& config,
    const IPropagationModel& propagation,
    const IScatterModel& scattering)
    : config_(config)
    ,

    propagation_(propagation)
    ,

    scattering_(scattering)
{
    const double wavelength = math::wavelengthM(config_.carrierFrequencyHz);

    /*
     * Effective receive aperture:
     *
     * Ae = G lambda^2 / (4 pi)
     */
    receiveApertureM2_ = config_.boresightGainLinear * wavelength * wavelength /
                         (4.0 * math::PI);

    // antenna's effective receiving area
}

double RadarReturnModel::calculate(
    const Ray& ray,
    const SurfaceHit& hit,
    double antennaGain,
    double sampleSolidAngleSr) const
{
    const double range = hit.distanceM;

    if (range <= 0.0 || range > config_.maxRangeM) {
        return 0.0;
    }

    /*
     * Outbound radar power density.
     */
    const double incidentPowerDensity =
        config_.transmitPowerW * config_.boresightGainLinear * antennaGain *
        propagation_.oneWayFactor(range, config_.carrierFrequencyHz);

    /*
     * Target scattering.
     */
    const double rcs = scattering_.radarCrossSectionM2(
        {hit,
         ray.direction,
         -ray.direction,
         config_.carrierFrequencyHz,
         range,
         sampleSolidAngleSr});

    /*
     * Return propagation.
     */
    const double returnedPowerDensity =
        incidentPowerDensity * rcs *
        propagation_.oneWayFactor(range, config_.carrierFrequencyHz);

    /*
     * Receive antenna.
     */
    return returnedPowerDensity * receiveApertureM2_ * antennaGain;
}

double RadarReturnModel::pathPower(
    const SurfaceHit& hit,
    const Vec3& incident,
    const Vec3& towardsRadar,
    double outLengthM,
    double backLengthM,
    double gainOut,
    double gainBack,
    double sampleSolidAngleSr) const
{
    if (!(outLengthM > 0.0) || !(backLengthM > 0.0)) {
        return 0.0;
    }

    const double incidentPowerDensity =
        config_.transmitPowerW * config_.boresightGainLinear * gainOut *
        propagation_.oneWayFactor(outLengthM, config_.carrierFrequencyHz);

    const double rcs = scattering_.radarCrossSectionM2(
        {hit,
         incident,
         towardsRadar,
         config_.carrierFrequencyHz,
         outLengthM,
         sampleSolidAngleSr});

    return incidentPowerDensity * rcs *
           propagation_.oneWayFactor(backLengthM, config_.carrierFrequencyHz) *
           receiveApertureM2_ * gainBack;
}

}  // namespace fmcw_radar
