#pragma once

#include "fmcw_radar/scattering/IScatterModel.hpp"

namespace fmcw_radar {

/*
 * EXT-SURF (lit review Sec. 5.3.1, eq. 47-48): surface reflectivity
 *
 *     eta(alpha) = R_eff [A + D cos^n(alpha)]
 *
 * per unit area seen by the ray, so a ray covering solid angle dOmega
 * at range R returns sigma_i = eta(alpha) R^2 dOmega. alpha is the angle
 * between the surface normal and the ray. A is the diffuse part (rough
 * surfaces return a little at any angle), D cos^n the specular part
 * (smooth surfaces return mainly where they face the radar).
 *
 * Because sigma scales with the area covered, a target smaller than the
 * beam keeps a fixed total RCS and follows R^-4, whatever the ray count.
 */
class SurfScatter final : public IScatterModel {
public:
    SurfScatter(double diffuse, double specular, double exponent, double reflectance);

    double radarCrossSectionM2(const ScatterQuery& query) const override;

    bool isAreaDensity() const override
    {
        return true;
    }

private:
    double diffuse_;
    double specular_;
    double exponent_;
    double reflectance_;
};

}  // namespace fmcw_radar
