#pragma once

#include <string>
#include <unordered_map>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/scattering/IScatterModel.hpp"

namespace fmcw_radar {

/*
 * EXT-ASPECT: aspect-dependent vessel RCS (see AspectRcsConfig).
 *
 * Returns the whole vessel's sigma(psi) for every ray that hits it;
 * the radar shares it over that vessel's rays (isPerTarget()). When the
 * bow direction is unknown, the table's mean over 0..180 deg is used.
 */
class AspectRcsScatter final : public IScatterModel {
public:
    using Table = AspectRcsConfig::Table;

    explicit AspectRcsScatter(const AspectRcsConfig& config);

    double radarCrossSectionM2(const ScatterQuery& query) const override;

    bool isPerTarget() const override
    {
        return true;
    }

    /*
     * Aspect psi [deg] in 0..180 between the bow and the direction to
     * the radar, both projected on the horizontal (XZ) plane; negative
     * when either projection is zero (unknown).
     */
    static double aspectDeg(const Vec3& forward, const Vec3& towardsRadar);

    static double interpolate(const Table& table, double psiDeg);

    // Mean of sigma over psi in [0, 180] (trapezoid, table clamped).
    static double mean(const Table& table);

    // Throws std::invalid_argument when the table is unusable.
    static void validate(const Table& table, const std::string& name);

private:
    struct Entry {
        Table table;
        double mean;
    };

    const Entry& entryFor(const SurfaceHit& hit) const;

    Entry default_;
    std::unordered_map<std::string, Entry> models_;
};

}  // namespace fmcw_radar
