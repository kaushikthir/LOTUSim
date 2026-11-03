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

    const double cosIncidence = std::clamp(
        std::abs(n.x * d.x + n.y * d.y + n.z * d.z) / (normalLength * directionLength),
        0.0,
        1.0);

    const double eta =
        reflectance_ * (diffuse_ + specular_ * std::pow(cosIncidence, exponent_));

    return eta * query.rangeM * query.rangeM * query.sampleSolidAngleSr;
}

}  // namespace fmcw_radar
