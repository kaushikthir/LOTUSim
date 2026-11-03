#pragma once

#include <cstddef>
#include <cstdint>
#include <gz/math/Matrix3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <lotusim_sensor_msgs/msg/radar_azimuth.hpp>
#include <memory>
#include <sdf/Geometry.hh>
#include <string>
#include <unordered_map>
#include <vector>

#include "fmcw_radar/IFmcwRadarScene.hpp"
#include "fmcw_radar/fmcw_radar.hpp"
#include "fmcw_radar/output/IntensityMapping.hpp"
#include "lotusim_sensor_base/exteroceptive_sensor.hpp"

namespace lotusim::sensor {

/*
 * Rotating FMCW radar.
 *
 * Each azimuth k is measured at its own simulation time
 * t_k = t0 + k / (N_theta * f_rot) against the scene as it is at that
 * step, and published as one lotusim_sensor_msgs/RadarAzimuth.
 *
 * Collision geometry is triangulated and given a BVH once, in the
 * collision's own frame. Each step only the per-collision transforms
 * are refreshed; rays are moved into each collision's frame to trace.
 */
class FmcwRadarSensor final : public ExteroceptiveSensor,
                              public fmcw_radar::IFmcwRadarScene {
public:
    FmcwRadarSensor(
        std::shared_ptr<spdlog::logger> logger,
        rclcpp::Node::SharedPtr node,
        const gz::sim::Entity& vessel_entity,
        const gz::sim::Entity& sensor_entity,
        const std::string& parent_name,
        const std::string& sensor_name);

    ~FmcwRadarSensor() override;

    bool CustomSensorLoad(const sdf::Sensor& sdf) override;

    bool UpdateSensor(
        const gz::sim::UpdateInfo& info,
        const gz::sim::EntityComponentManager& ecm) override;

    bool traceNearest(const fmcw_radar::Ray& ray, fmcw_radar::SurfaceHit& hit)
        const override;

    std::vector<fmcw_radar::RayTraceResult> traceNearestBatch(
        const std::vector<fmcw_radar::Ray>& rays) const override;

    // Bounding sphere of every collision in scope, for targeted rays.
    std::vector<fmcw_radar::TargetBound> targetBounds() const override;

private:
    struct Triangle {
        gz::math::Vector3d a;
        gz::math::Vector3d b;
        gz::math::Vector3d c;
        gz::math::Vector3d normal;
        gz::math::Vector3d boundsMin;
        gz::math::Vector3d boundsMax;
        gz::math::Vector3d centroid;
    };

    struct BvhNode {
        gz::math::Vector3d boundsMin;
        gz::math::Vector3d boundsMax;
        int left{-1};
        int right{-1};
        std::size_t start{0};
        std::size_t count{0};

        bool IsLeaf() const
        {
            return left < 0 && right < 0;
        }
    };

    /*
     * Per-collision data that does not change between steps: identity,
     * names, and the triangulated shape with its BVH, all in the
     * collision's own frame (scale already applied).
     */
    struct CollisionGeometry {
        std::int64_t objectId{-1};
        std::string objectName;
        std::int64_t modelId{-1};
        std::string modelName;
        std::int64_t collisionId{-1};
        std::string collisionName;
        std::int32_t materialId{-1};
        std::string materialName;

        std::vector<Triangle> triangles;
        std::vector<BvhNode> bvhNodes;
        int bvhRoot{-1};

        // Bounding sphere in the collision frame, for cheap ray culling.
        gz::math::Vector3d boundsCentre;
        double boundsRadius{0.0};
    };

    /*
     * One in-scope collision at the current step.
     *
     * local = rotation * radar + translation, where "radar" is the
     * FMCW frame (+X right, +Y up, -Z forward) used by the library.
     */
    struct CollisionInstance {
        const CollisionGeometry* geometry{nullptr};
        gz::math::Matrix3d rotation;
        gz::math::Vector3d translation;
        gz::math::Vector3d centreRadar;
        double radius{0.0};

        /*
         * Motion of the owning model relative to the radar, radar frame
         * (EXT-DOPPLER): a point p moves at linearVelocity +
         * angularVelocity x (p - motionOrigin). Zero when unknown.
         */
        gz::math::Vector3d linearVelocity;
        gz::math::Vector3d angularVelocity;
        gz::math::Vector3d motionOrigin;

        /*
         * Owning model's bow (+X, unit) and origin in the radar frame
         * (EXT-ASPECT). Zero when aspect RCS is off.
         */
        gz::math::Vector3d bow;
        gz::math::Vector3d modelOrigin;
    };

    struct RotationTiming {
        double sceneMs{0.0};
        double scanMs{0.0};
        double intersectionMs{0.0};
        double measurementMs{0.0};
        double clutterMs{0.0};
        double publishMs{0.0};
        // Radar height above the sea at the last scan [m].
        double seaHeightM{0.0};
        std::size_t updates{0};
        std::size_t hits{0};
    };

    void RefreshSceneInstances(const gz::sim::EntityComponentManager& ecm);

    void ForgetRemovedCollisions(const gz::sim::EntityComponentManager& ecm);

    const CollisionGeometry& CachedCollisionGeometry(
        gz::sim::Entity collision_entity,
        gz::sim::Entity owner_model,
        const sdf::Geometry& geometry,
        const gz::sim::EntityComponentManager& ecm);

    static void BuildBvh(CollisionGeometry& geometry);

    static int BuildBvhNode(
        std::vector<Triangle>& triangles,
        std::vector<BvhNode>& nodes,
        std::size_t start,
        std::size_t count);

    bool TraceOne(const fmcw_radar::Ray& ray, fmcw_radar::SurfaceHit& hit)
        const;

    static bool RayIntersectsAabb(
        const gz::math::Vector3d& origin,
        const gz::math::Vector3d& direction,
        const gz::math::Vector3d& boundsMin,
        const gz::math::Vector3d& boundsMax,
        double maximumDistance);

    static bool RayIntersectsTriangle(
        const gz::math::Vector3d& origin,
        const gz::math::Vector3d& direction,
        const Triangle& triangle,
        double& distance);

    void PublishAzimuth(const fmcw_radar::AzimuthProfile& profile);

    void LogRotation();

    rclcpp::Node::SharedPtr m_node;

    rclcpp::Publisher<lotusim_sensor_msgs::msg::RadarAzimuth>::SharedPtr
        m_azimuth_publisher;

    std::string m_radar_id;
    std::string m_azimuth_topic;

    std::unique_ptr<fmcw_radar::FmcwRadar> m_radar_model;
    std::unique_ptr<fmcw_radar::IntensityMapping> m_intensity_mapping;
    double m_noise_floor_db{0.0};

    gz::sim::Entity m_sensor_entity_id;

    std::unordered_map<gz::sim::Entity, CollisionGeometry> m_collision_cache;
    std::vector<CollisionInstance> m_instances;

    double m_max_range_m{1000.0};

    std::size_t m_collision_count{0};
    std::size_t m_triangle_count{0};

    // Rotation scheduling.
    bool m_rotation_started{false};
    double m_rotation_start_s{0.0};
    std::size_t m_next_azimuth{0};
    std::uint32_t m_rotation_index{0};

    RotationTiming m_rotation_timing;

    bool m_warned_empty_scene{false};
};

}  // namespace lotusim::sensor
