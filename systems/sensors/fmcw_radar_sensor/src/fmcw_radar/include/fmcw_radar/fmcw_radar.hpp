#pragma once

#include <memory>
#include <string>
#include <vector>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/FmcwRadarPrimitives.hpp"
#include "fmcw_radar/IFmcwRadarScene.hpp"

namespace fmcw_radar {

class IAntennaPattern;
class IPropagationModel;
class IScatterModel;
class IBeamSampler;
class INoiseModel;
class IClutterModel;
class IMeasurementModel;
class DopplerRangeBias;
class MultipathTracer;

class FmcwRadar {
public:
    explicit FmcwRadar(const std::string& configFile);

    explicit FmcwRadar(const FmcwRadarConfig& config);

    ~FmcwRadar();

    FmcwRadar(FmcwRadar&&) noexcept;

    FmcwRadar& operator=(FmcwRadar&&) noexcept;

    FmcwRadar(const FmcwRadar&) = delete;

    FmcwRadar& operator=(const FmcwRadar&) = delete;

    /*
     * Main radar entry point.
     */
    RadarFrame scan(
        const IFmcwRadarScene& scene,
        const RadarPose& pose,
        double timestampSeconds,
        const SeaGeometry& sea = SeaGeometry{}) const;

    /*
     * Scan azimuths [firstAzimuth, firstAzimuth + count) of the rotation
     * that started at rotationStartSeconds, against the scene as it is
     * now. Profile k is stamped t_k = start + k / (N_theta * f_rot).
     *
     * Calling this per azimuth as simulation time advances captures
     * target motion within a rotation. scan() covers all azimuths at once.
     *
     * sea places the radar above the sea for clutter; the default
     * (height 0) gives no sea return.
     */
    RadarFrame scanAzimuths(
        const IFmcwRadarScene& scene,
        const RadarPose& pose,
        double rotationStartSeconds,
        std::size_t firstAzimuth,
        std::size_t count,
        const SeaGeometry& sea = SeaGeometry{}) const;

    const FmcwRadarConfig& config() const;

    // Mean receiver noise power per range bin [W]; 0 without noise.
    double noiseFloorW() const;

private:
    FmcwRadarConfig config_;

    std::unique_ptr<IAntennaPattern> antenna_;

    std::unique_ptr<IPropagationModel> propagation_;

    std::unique_ptr<IScatterModel> scattering_;

    std::unique_ptr<IBeamSampler> sampler_;

    std::unique_ptr<INoiseModel> noise_;
    std::unique_ptr<IClutterModel> clutter_;
    std::unique_ptr<IMeasurementModel> measurement_;

    // EXT-DOPPLER; null when off.
    std::unique_ptr<DopplerRangeBias> doppler_;

    // EXT-MPATH; null when off.
    std::unique_ptr<MultipathTracer> multipath_;

    // Antenna power gain of each beam sample; constant across azimuths.
    std::vector<double> sampleGains_;

    // Grid window, for targeted sampling.
    double windowSolidAngleSr_{0.0};
};

}  // namespace fmcw_radar
