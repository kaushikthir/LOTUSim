#pragma once

/*
 * Test scene of oriented boxes in the radar frame (+X right, +Y up,
 * -Z forward). Each box can turn about +Y and carries the per-hit data
 * a Gazebo scene would give: object id, name, velocity, bow direction.
 */
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "fmcw_radar/IFmcwRadarScene.hpp"

namespace fmcw_radar::test {

struct Box {
    Vec3 centre;
    Vec3 halfSize;

    // Turn about +Y [rad]; positive turns local -Z (the bow) towards -X.
    double yawRad{0.0};

    std::int64_t objectId{-1};
    std::string name;

    Vec3 velocity;
    bool knownBow{true};
};

class BoxScene : public IFmcwRadarScene {
public:
    explicit BoxScene(std::vector<Box> boxes) : boxes_(std::move(boxes)) {}

    std::vector<TargetBound> targetBounds() const override
    {
        std::vector<TargetBound> bounds;

        for (const Box& box : boxes_) {
            const Vec3& h = box.halfSize;
            bounds.push_back({box.centre, std::sqrt(h.x * h.x + h.y * h.y + h.z * h.z)});
        }

        return bounds;
    }

    bool traceNearest(const Ray& ray, SurfaceHit& hit) const override
    {
        bool found = false;
        double nearest = ray.maxRangeM > 0.0 ? ray.maxRangeM
                                             : std::numeric_limits<double>::infinity();

        for (const Box& box : boxes_) {
            const double c = std::cos(box.yawRad);
            const double s = std::sin(box.yawRad);

            // World -> local: rotate by -yaw about +Y.
            const auto toLocal = [c, s](const Vec3& v) {
                return Vec3{c * v.x - s * v.z, v.y, s * v.x + c * v.z};
            };
            const auto toWorld = [c, s](const Vec3& v) {
                return Vec3{c * v.x + s * v.z, v.y, -s * v.x + c * v.z};
            };

            const Vec3 o = toLocal(ray.origin - box.centre);
            const Vec3 d = toLocal(ray.direction);

            double tNear = -std::numeric_limits<double>::infinity();
            double tFar = std::numeric_limits<double>::infinity();
            Vec3 normal;
            bool miss = false;

            const double origin[3] = {o.x, o.y, o.z};
            const double direction[3] = {d.x, d.y, d.z};
            const double half[3] = {box.halfSize.x, box.halfSize.y, box.halfSize.z};

            for (int axis = 0; axis < 3 && !miss; ++axis) {
                if (std::abs(direction[axis]) < 1e-15) {
                    miss = std::abs(origin[axis]) > half[axis];
                    continue;
                }

                double t0 = (-half[axis] - origin[axis]) / direction[axis];
                double t1 = (half[axis] - origin[axis]) / direction[axis];
                double sign = -1.0;

                if (t0 > t1) {
                    std::swap(t0, t1);
                    sign = 1.0;
                }

                if (t0 > tNear) {
                    tNear = t0;
                    normal = {};
                    (axis == 0 ? normal.x : axis == 1 ? normal.y : normal.z) = sign;
                }

                tFar = std::min(tFar, t1);
                miss = tNear > tFar;
            }

            // Hits from outside only (a ray starting inside sees nothing).
            if (miss || tNear <= 1e-9 || tNear >= nearest) {
                continue;
            }

            nearest = tNear;
            found = true;

            hit = {};
            hit.distanceM = tNear;
            hit.position = ray.origin + ray.direction * tNear;
            hit.normal = toWorld(normal);
            hit.objectId = box.objectId;
            hit.objectName = box.name;
            hit.modelName = box.name;
            hit.velocity = box.velocity;
            hit.modelForward = box.knownBow ? toWorld(Vec3{0.0, 0.0, -1.0}) : Vec3{};
            hit.modelPosition = box.centre;
        }

        return found;
    }

private:
    std::vector<Box> boxes_;
};

}  // namespace fmcw_radar::test
