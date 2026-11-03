#include <algorithm>
#include <cmath>
#include <complex>
#include <fmcw_radar/math/RadarMath.hpp>
#include <fmcw_radar/path/MultipathTracer.hpp>
#include <limits>

namespace fmcw_radar {

namespace {

// Offset of a new ray's origin off the surface it leaves [m].
constexpr double kSurfaceOffsetM = 1.0e-3;

// Paths whose reflection product falls below this are dropped.
constexpr double kMinimumGamma = 1.0e-12;

double dot(const Vec3& a, const Vec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double length(const Vec3& v)
{
    return std::sqrt(dot(v, v));
}

struct Path {
    std::size_t primary;
    Vec3 origin;
    Vec3 direction;  // unit
    double lengthM;  // radar to origin, along the path
    double gamma;    // product of power reflection coefficients
};

// A return leg to check: unblocked if nothing lies on the segment.
struct ShadowRequest {
    std::size_t primary;
    SurfaceHit hit;
    Vec3 incident;      // travel direction onto the scatterer
    Vec3 towardsRadar;  // direction leaving the scatterer
    Vec3 arrival;       // direction from the radar to where the echo arrives from
    double outLengthM;
    double backLengthM;
    double gamma;
    std::size_t firstRay;  // index into the shadow ray list
    std::size_t rayCount;  // 1 direct, 2 via the sea
};

Ray segmentRay(const Vec3& from, const Vec3& to)
{
    const Vec3 d = to - from;
    const double l = length(d);
    Ray ray;
    ray.direction = d * (1.0 / l);
    ray.origin = from;
    ray.maxRangeM = std::max(0.0, l - 2.0 * kSurfaceOffsetM);
    return ray;
}

}  // namespace

MultipathTracer::MultipathTracer(
    const FmcwRadarConfig& config,
    const IAntennaPattern& antenna)
    : config_(config)
    , antenna_(antenna)
    , wavelengthM_(math::wavelengthM(config.carrierFrequencyHz))
{
}

double MultipathTracer::seaReflectivity(double grazingRad) const
{
    const MultipathConfig& m = config_.multipath;

    const double s = std::sin(grazingRad);
    const double c = std::cos(grazingRad);

    // eps = eps' - j eps'' (ITU-R P.527 sign convention).
    const std::complex<double> eps(m.seaPermittivityRe, -m.seaPermittivityIm);
    const std::complex<double> root = std::sqrt(eps - c * c);

    const std::complex<double> fresnel =
        m.polarisation == "V" ? (eps * s - root) / (eps * s + root)
                              : (s - root) / (s + root);

    // Ament: rho_s = exp(-2 (2 pi sigma_h sin(psi) / lambda)^2), power rho_s^2.
    const double g = 2.0 * math::PI * m.seaRmsHeightM * s / wavelengthM_;
    const double rho = std::exp(-2.0 * g * g);

    return std::norm(fresnel) * rho * rho;
}

double MultipathTracer::gainTowards(const Vec3& u, double azimuthRad, double pitchRad)
    const
{
    const double azimuth =
        std::remainder(std::atan2(u.x, -u.z) - azimuthRad, 2.0 * math::PI);
    const double elevation = std::asin(std::clamp(u.y, -1.0, 1.0)) - pitchRad;

    return antenna_.powerGain(azimuth, elevation);
}

void MultipathTracer::trace(
    const IFmcwRadarScene& scene,
    const RadarPose& pose,
    double seaHeightM,
    const RadarReturnModel& returns,
    bool areaDensity,
    const std::vector<Ray>& rays,
    std::vector<RayTraceResult>& primaryResults,
    const std::vector<PrimaryRay>& primary,
    std::vector<std::vector<RangeContribution>>& extra) const
{
    const MultipathConfig& m = config_.multipath;
    const Vec3 radar = pose.position;

    const bool sea = m.seaMirror && seaHeightM > 0.0;
    const double seaY = radar.y - seaHeightM;

    // The radar's mirror image below the sea plane.
    const Vec3 radarImage{radar.x, 2.0 * seaY - radar.y, radar.z};

    std::vector<Path> paths;
    paths.reserve(rays.size());
    for (std::size_t i = 0; i < rays.size(); ++i) {
        const Vec3& d = rays[i].direction;
        paths.push_back({i, rays[i].origin, d * (1.0 / length(d)), 0.0, 1.0});
    }

    std::vector<RayTraceResult> traced;

    for (int generation = 0; generation < m.maxBounces && !paths.empty(); ++generation) {
        const std::vector<RayTraceResult>& results =
            generation == 0 ? primaryResults : traced;

        const bool canBounce = generation + 1 < m.maxBounces;

        std::vector<Path> next;
        std::vector<ShadowRequest> requests;
        std::vector<Ray> shadowRays;

        for (std::size_t i = 0; i < paths.size(); ++i) {
            const Path& path = paths[i];
            const RayTraceResult& result = results[i];
            const Vec3& d = path.direction;

            // Sea first?
            if (sea && d.y < 0.0) {
                const double tSea = (seaY - path.origin.y) / d.y;
                const bool seaFirst =
                    tSea > 0.0 && (!result.hit || tSea < result.surfaceHit.distanceM);

                if (seaFirst) {
                    if (generation == 0) {
                        primaryResults[i].hit = false;  // no direct return
                    }

                    const double gamma = path.gamma * seaReflectivity(std::asin(-d.y));

                    if (canBounce && gamma > kMinimumGamma) {
                        const Vec3 q = path.origin + d * tSea;
                        next.push_back({path.primary,
                                        {q.x, q.y + kSurfaceOffsetM, q.z},
                                        {d.x, -d.y, d.z},
                                        path.lengthM + tSea,
                                        gamma});
                    }
                    continue;
                }
            }

            if (!result.hit) {
                continue;
            }

            const SurfaceHit& hit = result.surfaceHit;
            const Vec3 p = path.origin + d * hit.distanceM;
            const double outLength = path.lengthM + hit.distanceM;

            Vec3 n = hit.normal * (1.0 / std::max(length(hit.normal), 1e-300));
            if (dot(n, d) > 0.0) {
                n = -n;
            }
            const Vec3 lifted = p + n * kSurfaceOffsetM;

            // Last scatter straight back (the direct return of a first hit
            // is the radar's normal return, not repeated here).
            if (generation > 0) {
                const Vec3 back = radar - p;
                const double backLength = length(back);
                if (backLength > kSurfaceOffsetM) {
                    const Vec3 u = back * (1.0 / backLength);
                    requests.push_back({path.primary, hit, d, u, -u, outLength,
                                        backLength, path.gamma, shadowRays.size(), 1});
                    shadowRays.push_back(segmentRay(lifted, radar));
                }
            }

            // Last scatter back via the sea mirror.
            if (sea && p.y > seaY + kSurfaceOffsetM) {
                const double t = (p.y - seaY) / (p.y - radarImage.y);
                const Vec3 q = p + (radarImage - p) * t;
                const Vec3 toSea = q - p;
                const double legA = length(toSea);
                const double legB = length(radar - q);
                const double grazing = std::asin((p.y - seaY) / legA);
                const double gamma = path.gamma * seaReflectivity(grazing);

                if (gamma > kMinimumGamma && legA > kSurfaceOffsetM && legB > kSurfaceOffsetM) {
                    const Vec3 u = toSea * (1.0 / legA);
                    const Vec3 arrival = (q - radar) * (1.0 / legB);
                    requests.push_back({path.primary, hit, d, u, arrival, outLength,
                                        legA + legB, gamma, shadowRays.size(), 2});
                    shadowRays.push_back(segmentRay(lifted, q));
                    shadowRays.push_back(
                        segmentRay({q.x, q.y + kSurfaceOffsetM, q.z}, radar));
                }
            }

            // Mirror bounce onwards.
            const double gamma = path.gamma * m.objectReflectionPower;
            if (canBounce && gamma > kMinimumGamma) {
                next.push_back({path.primary, lifted, d - n * (2.0 * dot(d, n)),
                                outLength, gamma});
            }
        }

        // Return legs.
        if (!shadowRays.empty()) {
            const std::vector<RayTraceResult> blocked = scene.traceNearestBatch(shadowRays);

            for (const ShadowRequest& request : requests) {
                bool clear = true;
                for (std::size_t k = 0; k < request.rayCount; ++k) {
                    clear = clear && !blocked[request.firstRay + k].hit;
                }
                if (!clear) {
                    continue;
                }

                const PrimaryRay& source = primary[request.primary];
                const double gainBack =
                    gainTowards(request.arrival, source.azimuthRad, pose.pitchRad);

                const double power =
                    request.gamma *
                    returns.pathPower(request.hit, request.incident, request.towardsRadar,
                                      request.outLengthM, request.backLengthM,
                                      source.gainOut, gainBack, source.solidAngleSr);

                extra[source.azimuthLocal].push_back(
                    {0.5 * (request.outLengthM + request.backLengthM),
                     power,
                     areaDensity ? 1.0 : source.weight});
            }
        }

        // Next bounce generation.
        paths = std::move(next);
        paths.erase(
            std::remove_if(paths.begin(), paths.end(),
                           [this](const Path& path) {
                               return path.lengthM >= 2.0 * config_.maxRangeM;
                           }),
            paths.end());

        if (!paths.empty()) {
            std::vector<Ray> bounceRays;
            bounceRays.reserve(paths.size());
            for (const Path& path : paths) {
                Ray ray;
                ray.origin = path.origin;
                ray.direction = path.direction;
                // A path longer than twice the range cannot be binned.
                ray.maxRangeM = 2.0 * config_.maxRangeM - path.lengthM;
                bounceRays.push_back(ray);
            }
            traced = scene.traceNearestBatch(bounceRays);
        }
    }
}

}  // namespace fmcw_radar
