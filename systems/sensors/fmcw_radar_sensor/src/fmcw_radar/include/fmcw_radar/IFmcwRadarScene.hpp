#pragma once

#include <vector>

#include "fmcw_radar/FmcwRadarPrimitives.hpp"

namespace fmcw_radar {

/*
 * Bounding sphere of one target in the radar frame, for targeted
 * sampling (see FmcwRadarConfig::samplingMode).
 */
struct TargetBound {
    Vec3 centre;
    double radiusM{0.0};
};

class IFmcwRadarScene {
public:
    virtual ~IFmcwRadarScene() = default;

    /*
     * Bounding spheres of everything that can return. Empty (the
     * default) means unknown: the radar then samples the whole beam
     * on its fixed grid.
     */
    virtual std::vector<TargetBound> targetBounds() const
    {
        return {};
    }

    /*
     * Query one ray.
     *
     * Kept for simple scene backends and backwards compatibility.
     */
    virtual bool traceNearest(const Ray& ray, SurfaceHit& hit) const = 0;

    /*
     * Query many rays at once.
     *
     * The default implementation calls traceNearest() repeatedly.
     * Accelerated CPU or GPU backends override this method.
     */
    virtual std::vector<RayTraceResult> traceNearestBatch(
        const std::vector<Ray>& rays) const
    {
        std::vector<RayTraceResult> results;
        results.resize(rays.size());

        for (std::size_t i = 0; i < rays.size(); ++i) {
            results[i].hit = traceNearest(rays[i], results[i].surfaceHit);
        }

        return results;
    }
};

}  // namespace fmcw_radar
