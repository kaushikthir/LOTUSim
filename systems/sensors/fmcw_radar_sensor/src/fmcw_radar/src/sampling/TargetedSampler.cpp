#include <algorithm>
#include <cmath>
#include <fmcw_radar/math/RadarMath.hpp>
#include <fmcw_radar/sampling/TargetedSampler.hpp>

namespace fmcw_radar {

namespace {

// Rays per box side, a safety cap for targets very close to the radar.
constexpr double kMaxSteps = 512.0;

struct Box {
    double az0, az1, el0, el1;
    double stepAz, stepEl;
};

double wrapAngle(double angle)
{
    return std::remainder(angle, 2.0 * math::PI);
}

}  // namespace

std::vector<BeamSample> targetedSamples(
    const std::vector<TargetBound>& bounds,
    double beamAzimuthRad,
    double pitchRad,
    const SamplingWindow& window,
    double spacingM,
    std::size_t maxRays)
{
    std::vector<Box> boxes;
    boxes.reserve(bounds.size());

    for (const TargetBound& bound : bounds) {
        const Vec3& c = bound.centre;
        const double horizontal = std::hypot(c.x, c.z);
        const double distance = std::hypot(horizontal, c.y);

        double azimuthHalf = math::PI;
        double elevationHalf = 0.5 * math::PI;
        double centreAzimuth = 0.0;
        double centreElevation = 0.0;

        if (distance > bound.radiusM) {
            const double angularRadius = std::asin(bound.radiusM / distance);
            centreAzimuth = wrapAngle(std::atan2(c.x, -c.z) - beamAzimuthRad);
            centreElevation = std::atan2(c.y, horizontal) - pitchRad;
            elevationHalf = angularRadius;
            const double cosElevation = std::cos(std::atan2(c.y, horizontal));
            azimuthHalf = cosElevation > std::sin(angularRadius)
                              ? std::asin(std::sin(angularRadius) / cosElevation)
                              : math::PI;
        }

        Box box;
        box.az0 = std::max(-window.halfAzimuthRad, centreAzimuth - azimuthHalf);
        box.az1 = std::min(window.halfAzimuthRad, centreAzimuth + azimuthHalf);
        box.el0 = std::max(-window.halfElevationRad, centreElevation - elevationHalf);
        box.el1 = std::min(window.halfElevationRad, centreElevation + elevationHalf);

        if (!(box.az1 > box.az0) || !(box.el1 > box.el0)) {
            continue;
        }

        const double nearSide = std::max(0.5, distance - bound.radiusM);
        const double step = spacingM / nearSide;
        const double nAz = std::min(kMaxSteps, std::ceil((box.az1 - box.az0) /
                                                         std::min(step, window.gridAzimuthStepRad)));
        const double nEl = std::min(kMaxSteps, std::ceil((box.el1 - box.el0) /
                                                         std::min(step, window.gridElevationStepRad)));
        box.stepAz = (box.az1 - box.az0) / nAz;
        box.stepEl = (box.el1 - box.el0) / nEl;
        boxes.push_back(box);
    }

    // Ray budget: widen every box's spacing by the same factor if needed.
    double total = 0.0;
    for (const Box& box : boxes) {
        total += std::round((box.az1 - box.az0) / box.stepAz) *
                 std::round((box.el1 - box.el0) / box.stepEl);
    }
    if (maxRays > 0 && total > static_cast<double>(maxRays)) {
        const double widen = std::sqrt(total / static_cast<double>(maxRays));
        for (Box& box : boxes) {
            const double nAz = std::max(1.0, std::floor((box.az1 - box.az0) / (box.stepAz * widen)));
            const double nEl = std::max(1.0, std::floor((box.el1 - box.el0) / (box.stepEl * widen)));
            box.stepAz = (box.az1 - box.az0) / nAz;
            box.stepEl = (box.el1 - box.el0) / nEl;
        }
    }

    // Finest boxes first; coarser boxes skip directions already covered.
    std::sort(boxes.begin(), boxes.end(), [](const Box& a, const Box& b) {
        return a.stepAz * a.stepEl < b.stepAz * b.stepEl;
    });

    std::vector<BeamSample> samples;

    for (std::size_t i = 0; i < boxes.size(); ++i) {
        const Box& box = boxes[i];
        const auto nAz = static_cast<int>(std::lround((box.az1 - box.az0) / box.stepAz));
        const auto nEl = static_cast<int>(std::lround((box.el1 - box.el0) / box.stepEl));

        for (int y = 0; y < nEl; ++y) {
            const double elevation = box.el0 + (y + 0.5) * box.stepEl;

            for (int x = 0; x < nAz; ++x) {
                const double azimuth = box.az0 + (x + 0.5) * box.stepAz;

                bool covered = false;
                for (std::size_t j = 0; j < i && !covered; ++j) {
                    const Box& earlier = boxes[j];
                    covered = azimuth >= earlier.az0 && azimuth < earlier.az1 &&
                              elevation >= earlier.el0 && elevation < earlier.el1;
                }
                if (covered) {
                    continue;
                }

                const double solidAngle =
                    box.stepAz * box.stepEl * std::max(0.0, std::cos(elevation));

                samples.push_back(
                    {azimuth,
                     elevation,
                     window.solidAngleSr > 0.0 ? solidAngle / window.solidAngleSr : 0.0,
                     solidAngle});
            }
        }
    }

    return samples;
}

}  // namespace fmcw_radar
