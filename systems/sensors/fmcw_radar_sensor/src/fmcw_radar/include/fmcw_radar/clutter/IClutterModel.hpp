#pragma once

#include <cstddef>

#include "fmcw_radar/FmcwRadarPrimitives.hpp"

namespace fmcw_radar {

struct ClutterContext {
    std::size_t azimuthIndex{0};

    double timestampSeconds{0.0};

    // Beam azimuth relative to the platform bow, clockwise [rad].
    double azimuthRad{0.0};

    SeaGeometry sea;
};

/*
 * EXT-CLUTTER: sea clutter added after measurement formation,
 * I <- I + C_sea (lit review Sec. 5.3.9, Table 5). Applied before
 * receiver noise; both are additive, so the order does not change
 * the result.
 */
class IClutterModel {
public:
    virtual ~IClutterModel() = default;

    virtual void apply(AzimuthProfile& profile, const ClutterContext& context)
        const = 0;
};

class NoClutter final : public IClutterModel {
public:
    void apply(AzimuthProfile&, const ClutterContext&) const override {}
};

}  // namespace fmcw_radar
