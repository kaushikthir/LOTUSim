#pragma once

#include <cstddef>
#include <vector>

#include "fmcw_radar/FmcwRadarPrimitives.hpp"
#include "fmcw_radar/IFmcwRadarScene.hpp"

namespace fmcw_radar {

struct SamplingWindow {
    // Half-spans of the sampled beam window [rad].
    double halfAzimuthRad{0.0};
    double halfElevationRad{0.0};

    // The fixed grid's steps; targeted rays are never coarser.
    double gridAzimuthStepRad{0.0};
    double gridElevationStepRad{0.0};

    // Sum of the grid samples' solid angles [sr], for the constant-RCS
    // weights (so they mean the same as on the grid).
    double solidAngleSr{0.0};
};

/*
 * Rays for one beam direction, laid only over the angular box of each
 * target's bounding sphere that falls inside the window, at a spacing
 * of spacingM on the target (angle = spacing / distance to its near
 * side). Each sample carries its own solid angle and weight. Directions
 * covered by an earlier (finer) box are skipped, so overlapping
 * targets are not counted twice.
 *
 * maxRays caps the rays for this beam direction: a large target close
 * in (a 100 m ship at 200 m) would otherwise need tens of thousands.
 * Above the cap every box's spacing is widened by the same factor.
 */
std::vector<BeamSample> targetedSamples(
    const std::vector<TargetBound>& bounds,
    double beamAzimuthRad,
    double pitchRad,
    const SamplingWindow& window,
    double spacingM,
    std::size_t maxRays);

}  // namespace fmcw_radar
