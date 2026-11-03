#pragma once

#include <cstddef>
#include <vector>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/FmcwRadarPrimitives.hpp"
#include "fmcw_radar/IFmcwRadarScene.hpp"
#include "fmcw_radar/antenna/IAntennaPattern.hpp"
#include "fmcw_radar/output/IMeasurementModel.hpp"
#include "fmcw_radar/response/RadarReturnModel.hpp"

namespace fmcw_radar {

/*
 * EXT-MPATH (see MultipathConfig): the extra returns of one scan.
 *
 * Starting from the primary rays and their first hits, each path is
 * followed as a mirror chain: at an object hit the ray reflects
 * (r = d - 2 (d.n) n, power x object_reflection_power); with the sea
 * mirror on, a ray that reaches the sea plane first reflects there
 * (power x |Fresnel|^2 x Ament roughness) and loses its direct return.
 * Every object hit after at least one bounce returns to the radar
 * directly; with the sea mirror, every object hit also returns via the
 * sea. Both return legs are checked with shadow rays. Each bounce
 * generation and each set of shadow rays is one traceNearestBatch call.
 *
 * Limits: mirrors only (no diffraction, no diffuse bounce rays); an
 * object-object path is found only from the side whose surface the
 * primary ray hits first, so such paths are counted one way (up to 3 dB
 * low); the sea is a flat plane under a level radar; no Doppler shift
 * on bounced returns.
 */
class MultipathTracer {
public:
    // One primary ray, in the order of the scan's ray list.
    struct PrimaryRay {
        std::size_t azimuthLocal{0};   // profile index within the scan call
        double azimuthRad{0.0};        // beam azimuth of that profile
        double gainOut{0.0};           // antenna power gain of this ray
        double weight{0.0};            // sample weight (if not area density)
        double solidAngleSr{0.0};
    };

    MultipathTracer(const FmcwRadarConfig& config, const IAntennaPattern& antenna);

    /*
     * Adds the multipath returns of every profile to extra[azimuthLocal].
     * Clears the hit of primary rays that reach the sea first, so that
     * their direct return is dropped. seaHeightM <= 0: no sea mirror.
     */
    void trace(
        const IFmcwRadarScene& scene,
        const RadarPose& pose,
        double seaHeightM,
        const RadarReturnModel& returns,
        bool areaDensity,
        const std::vector<Ray>& rays,
        std::vector<RayTraceResult>& primaryResults,
        const std::vector<PrimaryRay>& primary,
        std::vector<std::vector<RangeContribution>>& extra) const;

    // Sea power reflection coefficient at grazing angle [rad]:
    // |Fresnel|^2 for the configured polarisation x Ament rho_s^2.
    double seaReflectivity(double grazingRad) const;

    // Antenna power gain towards unit direction u (radar frame) while
    // the beam points at azimuthRad with pitch pitchRad.
    double gainTowards(const Vec3& u, double azimuthRad, double pitchRad) const;

private:
    const FmcwRadarConfig& config_;
    const IAntennaPattern& antenna_;
    double wavelengthM_;
};

}  // namespace fmcw_radar
