#pragma once

#include "fmcw_radar/FmcwRadarPrimitives.hpp"

namespace fmcw_radar {

/*
 * Everything a scattering model may need about one ray hit.
 */
struct ScatterQuery {
    const SurfaceHit& hit;

    Vec3 incidentDirection;
    Vec3 returnDirection;

    double frequencyHz{0.0};

    double rangeM{0.0};

    // Solid angle the ray's beam sample represents [sr].
    double sampleSolidAngleSr{0.0};
};

class IScatterModel {
public:
    virtual ~IScatterModel() = default;

    /*
     * Radar cross section [m^2] contributed by this one ray.
     */
    virtual double radarCrossSectionM2(const ScatterQuery& query) const = 0;

    /*
     * True when radarCrossSectionM2() already scales with the area the
     * ray covers (R^2 * solid angle). Each ray then contributes its full
     * power, with no extra beam-sample weight.
     *
     * False for models that give one target-level RCS per ray; those
     * rays are weighted by their normalised sample weight instead.
     */
    virtual bool isAreaDensity() const
    {
        return false;
    }
};

}  // namespace fmcw_radar
