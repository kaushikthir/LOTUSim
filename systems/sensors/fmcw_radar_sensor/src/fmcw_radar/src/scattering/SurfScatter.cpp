#include <algorithm>
#include <cmath>
#include <fmcw_radar/scattering/SurfScatter.hpp>
#include <stdexcept>

namespace fmcw_radar {

SurfScatter::SurfScatter(
    double diffuse,
    double specular,
    double exponent,
    double reflectance)
    : diffuse_(diffuse)
    , specular_(specular)
    , exponent_(exponent)
    , reflectance_(reflectance)
{
    if (!(diffuse_ >= 0.0) || !(specular_ >= 0.0) || !(exponent_ >= 0.0) ||
        !(reflectance_ >= 0.0)) {
        throw std::invalid_argument("EXT-SURF parameters must not be negative");
    }
}

double SurfScatter::radarCrossSectionM2(const ScatterQuery& query) const
{
    const Vec3& n = query.hit.normal;
    const Vec3& d = query.incidentDirection;

    const double normalLength = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    const double directionLength = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);

    if (!(normalLength > 0.0) || !(directionLength > 0.0)) {
        return 0.0;
    }

    const Vec3& r = query.returnDirection;
    // A zero return direction means "not given": monostatic, as before.
    const bool monostatic = (r.x == -d.x && r.y == -d.y && r.z == -d.z) ||
                            (r.x == 0.0 && r.y == 0.0 && r.z == 0.0);

    /*
     * Monostatic (every direct return): angle between the normal and the
     * ray. Bistatic (EXT-MPATH last bounce): the specular lobe is centred
     * on the half vector h = (r - d) / |r - d| (Blinn-Phong), so a return
     * leaving along the mirror direction is the brightest, as at a
     * corner reflector.
     */
    double cosIncidence = 0.0;

    if (monostatic) {
        cosIncidence = std::clamp(
            std::abs(n.x * d.x + n.y * d.y + n.z * d.z) / (normalLength * directionLength),
            0.0,
            1.0);
    } else {
        const double returnLength = std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z);
        if (!(returnLength > 0.0)) {
            return 0.0;
        }
        const Vec3 h{r.x / returnLength - d.x / directionLength,
                     r.y / returnLength - d.y / directionLength,
                     r.z / returnLength - d.z / directionLength};
        const double hLength = std::sqrt(h.x * h.x + h.y * h.y + h.z * h.z);
        if (!(hLength > 0.0)) {
            return 0.0;
        }
        cosIncidence = std::clamp(
            std::abs(n.x * h.x + n.y * h.y + n.z * h.z) / (normalLength * hLength),
            0.0,
            1.0);
    }

    const double eta =
        reflectance_ * (diffuse_ + specular_ * std::pow(cosIncidence, exponent_));

    return eta * query.rangeM * query.rangeM * query.sampleSolidAngleSr;
}

}  // namespace fmcw_radar
