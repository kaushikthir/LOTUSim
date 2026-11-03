#pragma once

#include <cstdint>

#include "fmcw_radar/noise/INoiseModel.hpp"

namespace fmcw_radar {

/*
 * Receiver (thermal) noise after range processing.
 *
 * Complex Gaussian noise has exponentially distributed power, so each
 * range bin gets an independent exponential sample with mean
 *
 *     N = power_w * 10^(temperature_offset_db / 10)
 *
 * added to its signal power. The sequence is a pure function of the
 * seed, the azimuth timestamp and the azimuth index, so the same config
 * and seed always give identical output (spec REP-1).
 *
 * Calibration (MAS10, 25 m^2 corner reflector, EIRP 0.398 W, 30.2 dBi):
 * measured SNR 61 / 50 / 38.5 dB at 100 / 200 / 400 m. A least-squares
 * fit of the R^-4 radar equation to all three gives N ~ 5.2e-19 W per
 * bin (-182.8 dBW); residuals are within about +-1 dB. (The data falls
 * slightly slower than R^-4, about R^-3.7.)
 */
class ThermalNoise final : public INoiseModel {
public:
    ThermalNoise(double powerW, double temperatureOffsetDb, std::uint64_t seed);

    void apply(AzimuthProfile& profile, const NoiseContext& context)
        const override;

    double meanPowerW() const override;

private:
    double meanPowerW_;
    std::uint64_t seed_;
};

}  // namespace fmcw_radar
