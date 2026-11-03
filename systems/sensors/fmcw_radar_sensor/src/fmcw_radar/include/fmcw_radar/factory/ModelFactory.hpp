#pragma once

#include <memory>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/antenna/IAntennaPattern.hpp"
#include "fmcw_radar/clutter/IClutterModel.hpp"
#include "fmcw_radar/noise/INoiseModel.hpp"
#include "fmcw_radar/output/IMeasurementModel.hpp"
#include "fmcw_radar/propagation/IPropagationModel.hpp"
#include "fmcw_radar/sampling/IBeamSampler.hpp"
#include "fmcw_radar/scattering/IScatterModel.hpp"

namespace fmcw_radar {

std::unique_ptr<IAntennaPattern> makeAntennaPattern(
    const FmcwRadarConfig& config);

std::unique_ptr<IPropagationModel> makePropagationModel(
    const FmcwRadarConfig& config);

std::unique_ptr<IScatterModel> makeScatterModel(const FmcwRadarConfig& config);

std::unique_ptr<IBeamSampler> makeBeamSampler(const FmcwRadarConfig& config);

std::unique_ptr<INoiseModel> makeNoiseModel(const FmcwRadarConfig& config);

// The antenna must outlive the returned model.
std::unique_ptr<IClutterModel> makeClutterModel(
    const FmcwRadarConfig& config,
    const IAntennaPattern& antenna);

std::unique_ptr<IMeasurementModel> makeMeasurementModel(
    const FmcwRadarConfig& config);

}  // namespace fmcw_radar
