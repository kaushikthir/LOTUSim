#pragma once

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/propagation/IPropagationModel.hpp"

namespace fmcw_radar {

/*
 * EXT-WEATHER: free-space spreading plus gas, rain and fog attenuation,
 * one way
 *
 *     F(R) = 1 / (4 pi R^2) * 10^(-alpha R_km / 10)
 *
 * so the radar's two-way loss is 10^(-2 alpha R_km / 10)
 * (Thieling et al. 2021, eq. 9). alpha is uniform along the path.
 */
class AtmosphericPropagation final : public IPropagationModel {
public:
    explicit AtmosphericPropagation(double attenuationDbPerKm);

    double oneWayFactor(double distanceM, double frequencyHz) const override;

    double attenuationDbPerKm() const
    {
        return attenuationDbPerKm_;
    }

private:
    double attenuationDbPerKm_;
};

namespace weather {

// ITU-R P.838-3 specific rain attenuation k R^alpha [dB/km].
double rainDbPerKm(double rateMmH, double k, double alpha);

/*
 * ITU-R P.840 liquid-water specific attenuation coefficient K_l
 * [(dB/km)/(g/m^3)], double-Debye model of the permittivity of water.
 */
double fogCoefficient(double frequencyHz, double temperatureC);

// gas + rain + fog [dB/km] for the configured weather; 0 when off.
double attenuationDbPerKm(const FmcwRadarConfig& config);

}  // namespace weather

}  // namespace fmcw_radar
