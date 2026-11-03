#pragma once

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/FmcwRadarPrimitives.hpp"
#include "fmcw_radar/propagation/IPropagationModel.hpp"
#include "fmcw_radar/scattering/IScatterModel.hpp"

namespace fmcw_radar {

class RadarReturnModel {
public:
    RadarReturnModel(
        const FmcwRadarConfig& config,
        const IPropagationModel& propagation,
        const IScatterModel& scattering);

    double calculate(
        const Ray& ray,
        const SurfaceHit& hit,
        double antennaGain,
        double sampleSolidAngleSr) const;

    /*
     * EXT-MPATH: power from a last scatterer reached over outgoing length
     * outLengthM (gain gainOut) that returns over backLengthM (gain
     * gainBack). incident = travel direction onto the scatterer,
     * towardsRadar = direction it leaves towards the radar (both unit).
     * Without reflection losses; the caller multiplies by Gamma.
     */
    double pathPower(
        const SurfaceHit& hit,
        const Vec3& incident,
        const Vec3& towardsRadar,
        double outLengthM,
        double backLengthM,
        double gainOut,
        double gainBack,
        double sampleSolidAngleSr) const;

private:
    const FmcwRadarConfig& config_;

    const IPropagationModel& propagation_;

    const IScatterModel& scattering_;

    double receiveApertureM2_;
};

}  // namespace fmcw_radar
