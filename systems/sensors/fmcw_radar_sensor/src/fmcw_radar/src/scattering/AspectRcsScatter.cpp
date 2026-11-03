#include <algorithm>
#include <cmath>
#include <fmcw_radar/math/RadarMath.hpp>
#include <fmcw_radar/scattering/AspectRcsScatter.hpp>
#include <stdexcept>

namespace fmcw_radar {

AspectRcsScatter::AspectRcsScatter(const AspectRcsConfig& config)
{
    validate(config.defaultTable, "default");
    default_ = {config.defaultTable, mean(config.defaultTable)};

    for (const auto& [name, table] : config.models) {
        validate(table, name);
        models_[name] = {table, mean(table)};
    }
}

void AspectRcsScatter::validate(const Table& table, const std::string& name)
{
    if (table.empty()) {
        throw std::invalid_argument("aspect_rcs table \"" + name + "\" is empty");
    }

    for (std::size_t i = 0; i < table.size(); ++i) {
        const auto& [deg, sigma] = table[i];

        if (!(deg >= 0.0 && deg <= 180.0) || !(sigma >= 0.0) || !std::isfinite(sigma)) {
            throw std::invalid_argument(
                "aspect_rcs table \"" + name +
                "\": angles must be 0..180 deg and RCS not negative");
        }

        if (i > 0 && !(deg > table[i - 1].first)) {
            throw std::invalid_argument(
                "aspect_rcs table \"" + name + "\": angles must increase");
        }
    }
}

double AspectRcsScatter::aspectDeg(const Vec3& forward, const Vec3& towardsRadar)
{
    const double fx = forward.x;
    const double fz = forward.z;
    const double rx = towardsRadar.x;
    const double rz = towardsRadar.z;

    const double norms = std::hypot(fx, fz) * std::hypot(rx, rz);

    if (!(norms > 0.0)) {
        return -1.0;
    }

    const double cosine = std::clamp((fx * rx + fz * rz) / norms, -1.0, 1.0);

    return std::acos(cosine) * 180.0 / math::PI;
}

double AspectRcsScatter::interpolate(const Table& table, double psiDeg)
{
    if (psiDeg <= table.front().first) {
        return table.front().second;
    }

    if (psiDeg >= table.back().first) {
        return table.back().second;
    }

    const auto upper = std::upper_bound(
        table.begin(),
        table.end(),
        psiDeg,
        [](double value, const std::pair<double, double>& row) {
            return value < row.first;
        });
    const auto lower = upper - 1;

    const double t = (psiDeg - lower->first) / (upper->first - lower->first);

    return lower->second + t * (upper->second - lower->second);
}

double AspectRcsScatter::mean(const Table& table)
{
    // Rows plus the clamped ends at 0 and 180 deg, then trapezoids.
    Table points;
    points.reserve(table.size() + 2);

    if (table.front().first > 0.0) {
        points.push_back({0.0, table.front().second});
    }
    points.insert(points.end(), table.begin(), table.end());
    if (table.back().first < 180.0) {
        points.push_back({180.0, table.back().second});
    }

    if (points.size() == 1) {
        return points.front().second;
    }

    double area = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        area += 0.5 * (points[i].second + points[i - 1].second) *
                (points[i].first - points[i - 1].first);
    }

    return area / 180.0;
}

const AspectRcsScatter::Entry& AspectRcsScatter::entryFor(const SurfaceHit& hit) const
{
    for (const std::string* name : {&hit.objectName, &hit.modelName}) {
        if (name->empty()) {
            continue;
        }

        const auto found = models_.find(*name);
        if (found != models_.end()) {
            return found->second;
        }
    }

    return default_;
}

double AspectRcsScatter::radarCrossSectionM2(const ScatterQuery& query) const
{
    const Entry& entry = entryFor(query.hit);

    /*
     * One aspect per vessel: seen from its origin when known, so every
     * ray on the hull reads the same table row; else along this ray.
     */
    const Vec3& p = query.hit.modelPosition;
    const bool knownPosition = p.x != 0.0 || p.y != 0.0 || p.z != 0.0;
    const Vec3 towardsRadar = knownPosition ? -p : query.returnDirection;

    const double psi = aspectDeg(query.hit.modelForward, towardsRadar);

    return psi < 0.0 ? entry.mean : interpolate(entry.table, psi);
}

}  // namespace fmcw_radar
