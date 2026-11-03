#pragma once

#include "fmcw_radar/FmcwRadarConfig.hpp"

namespace fmcw_radar {

/*
 * Expands shorthand settings and enforces the extension dependency
 * rules (SRS 6.2) before any model is built. Returns the resolved
 * config; throws std::invalid_argument with a readable reason for an
 * unknown setting or an invalid combination:
 *
 *   - accumulation "coherent" requires phase (EXT-COHERENT -> EXT-PHASE)
 *   - accumulation "max" only with direct cells, i.e. psf "none"
 *   - a constant-gain antenna must not sample beyond its beamwidth,
 *     otherwise the beam is silently widened
 */
FmcwRadarConfig resolveAndValidate(const FmcwRadarConfig& config);

}  // namespace fmcw_radar
