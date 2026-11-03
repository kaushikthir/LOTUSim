#include "fmcw_radar_sensor/fmcw_radar_sensor.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <limits>
#include <map>
#include <unordered_map>
#include <sdf/Element.hh>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/config/ConfigLoader.hpp"
#include "fmcw_radar/propagation/AtmosphericPropagation.hpp"
#include "fmcw_radar/signal/DopplerRangeBias.hpp"

namespace {

std::string SanitizeRosToken(std::string value)
{
    std::string output;
    output.reserve(value.size());

    for (const unsigned char character : value) {
        if (std::isalnum(character) || character == '_') {
            output.push_back(static_cast<char>(std::tolower(character)));
        } else if (output.empty() || output.back() != '_') {
            output.push_back('_');
        }
    }

    while (!output.empty() && output.front() == '_') {
        output.erase(output.begin());
    }

    while (!output.empty() && output.back() == '_') {
        output.pop_back();
    }

    if (output.empty()) {
        return "unnamed";
    }

    if (std::isdigit(static_cast<unsigned char>(output.front()))) {
        output.insert(output.begin(), 'r');
        output.insert(output.begin() + 1, '_');
    }

    return output;
}

std::string VesselNameFromParent(const std::string& parent_name)
{
    std::vector<std::string> parts;
    std::string current;

    for (std::size_t index = 0; index < parent_name.size(); ++index) {
        const bool double_colon = index + 1 < parent_name.size() &&
                                  parent_name[index] == ':' &&
                                  parent_name[index + 1] == ':';

        const bool separator = double_colon || parent_name[index] == '/';

        if (separator) {
            if (!current.empty()) {
                parts.push_back(current);
                current.clear();
            }

            if (double_colon) {
                ++index;
            }

            continue;
        }

        current.push_back(parent_name[index]);
    }

    if (!current.empty()) {
        parts.push_back(current);
    }

    for (const std::string& part : parts) {
        const std::string clean = SanitizeRosToken(part);

        if (!clean.empty() && clean != "world" && clean != "lotusim") {
            return clean;
        }
    }

    return "vessel";
}

std::string BuildRadarTopic(
    const std::string& parent_name,
    const std::string& sensor_name,
    const std::string& suffix)
{
    return "/" + VesselNameFromParent(parent_name) + "/" +
           SanitizeRosToken(sensor_name) + "/" + SanitizeRosToken(suffix);
}

constexpr double kIntersectionEpsilon = 1.0e-8;
constexpr std::size_t kBvhLeafSize = 8;

double AxisValue(const gz::math::Vector3d& value, int axis)
{
    if (axis == 0) {
        return value.X();
    }

    if (axis == 1) {
        return value.Y();
    }

    return value.Z();
}

gz::math::Vector3d ComponentMinimum(
    const gz::math::Vector3d& a,
    const gz::math::Vector3d& b)
{
    return {
        std::min(a.X(), b.X()),
        std::min(a.Y(), b.Y()),
        std::min(a.Z(), b.Z())};
}

gz::math::Vector3d ComponentMaximum(
    const gz::math::Vector3d& a,
    const gz::math::Vector3d& b)
{
    return {
        std::max(a.X(), b.X()),
        std::max(a.Y(), b.Y()),
        std::max(a.Z(), b.Z())};
}

/*
 * The radar is configured by one file inside this package, independent
 * of the vessel model. Lookup order:
 *   1. $FMCW_RADAR_CONFIG (full path), for one-off experiments
 *   2. configs/radar.json in the source tree, so edits apply on the
 *      next spawn without rebuilding
 *   3. the installed share/fmcw_radar_sensor/configs/radar.json
 */
std::string ResolveRadarConfigPath()
{
    if (const char* override_path = std::getenv("FMCW_RADAR_CONFIG");
        override_path != nullptr && *override_path != '\0') {
        return override_path;
    }

#ifdef FMCW_RADAR_SOURCE_CONFIG_DIR
    const std::string source_path =
        std::string(FMCW_RADAR_SOURCE_CONFIG_DIR) + "/radar.json";

    if (std::ifstream(source_path).good()) {
        return source_path;
    }
#endif

    return ament_index_cpp::get_package_share_directory("fmcw_radar_sensor") +
           "/configs/radar.json";
}

/*
 * Extracts the asset folder name (e.g. "wamv") from the first visual mesh
 * URI of a model, matching either ".../models/<name>/..." or
 * "model://<name>/...". Returns an empty string if none is found.
 */
std::string ModelNameFromVisuals(const sdf::Model& model)
{
    for (std::uint64_t link_index = 0; link_index < model.LinkCount();
         ++link_index) {
        const sdf::Link* link = model.LinkByIndex(link_index);

        if (!link) {
            continue;
        }

        for (std::uint64_t visual_index = 0;
             visual_index < link->VisualCount();
             ++visual_index) {
            const sdf::Visual* visual = link->VisualByIndex(visual_index);

            if (!visual || !visual->Geom()) {
                continue;
            }

            const sdf::Mesh* mesh = visual->Geom()->MeshShape();

            if (!mesh) {
                continue;
            }

            const std::string uri = mesh->Uri();

            for (const std::string marker : {"/models/", "model://"}) {
                const std::size_t marker_start = uri.find(marker);

                if (marker_start == std::string::npos) {
                    continue;
                }

                const std::size_t name_start = marker_start + marker.size();
                const std::size_t name_end = uri.find('/', name_start);

                if (name_end != std::string::npos) {
                    return uri.substr(name_start, name_end - name_start);
                }
            }
        }
    }

    return {};
}

/*
 * World-frame motion of a model, for EXT-DOPPLER: a point p moves at
 * linear + angular x (p - origin). Read from the first link that carries
 * WorldLinearVelocity (LOTUSim's physics interface enables it on each
 * vessel's base link); zero for models without it (e.g. static ones).
 */
struct WorldMotion {
    gz::math::Vector3d linear;
    gz::math::Vector3d angular;
    gz::math::Vector3d origin;
};

WorldMotion ModelWorldMotion(
    gz::sim::Entity model,
    const gz::sim::EntityComponentManager& ecm)
{
    WorldMotion motion;
    motion.origin = gz::sim::worldPose(model, ecm).Pos();

    for (const gz::sim::Entity link :
         ecm.ChildrenByComponents(model, gz::sim::components::Link())) {
        const auto* linear =
            ecm.Component<gz::sim::components::WorldLinearVelocity>(link);

        if (!linear) {
            continue;
        }

        motion.linear = linear->Data();

        if (const auto* angular =
                ecm.Component<gz::sim::components::WorldAngularVelocity>(link)) {
            motion.angular = angular->Data();
        }

        motion.origin = gz::sim::worldPose(link, ecm).Pos();
        break;
    }

    return motion;
}

/*
 * Closed-surface check for a triangle soup (spec SCN-2). Vertices are
 * welded on a 10 um grid so split UV/normal seams count as shared.
 * A closed (watertight) mesh has every edge used by exactly two
 * triangles; an edge used once borders a hole that rays can pass
 * through.
 */
struct SurfaceCheck {
    std::size_t edges{0};
    std::size_t openEdges{0};
    std::size_t nonManifoldEdges{0};
};

SurfaceCheck CheckClosedSurface(const std::vector<gz::math::Vector3d>& vertices)
{
    constexpr double kWeldM = 1.0e-5;

    std::map<std::array<long long, 3>, std::size_t> ids;
    std::map<std::pair<std::size_t, std::size_t>, std::size_t> edgeUse;

    const auto idOf = [&ids](const gz::math::Vector3d& v) {
        const std::array<long long, 3> key{
            std::llround(v.X() / kWeldM),
            std::llround(v.Y() / kWeldM),
            std::llround(v.Z() / kWeldM)};
        return ids.emplace(key, ids.size()).first->second;
    };

    for (std::size_t i = 0; i + 2 < vertices.size(); i += 3) {
        const std::size_t corner[3] = {
            idOf(vertices[i]), idOf(vertices[i + 1]), idOf(vertices[i + 2])};

        if (corner[0] == corner[1] || corner[1] == corner[2] ||
            corner[0] == corner[2]) {
            continue;  // degenerate, skipped by the tracer as well
        }

        for (int e = 0; e < 3; ++e) {
            const std::size_t a = corner[e];
            const std::size_t b = corner[(e + 1) % 3];
            ++edgeUse[{std::min(a, b), std::max(a, b)}];
        }
    }

    SurfaceCheck check;
    check.edges = edgeUse.size();

    for (const auto& [edge, uses] : edgeUse) {
        (void)edge;

        if (uses == 1) {
            ++check.openEdges;
        } else if (uses > 2) {
            ++check.nonManifoldEdges;
        }
    }

    return check;
}

}  // namespace

namespace lotusim::sensor {

FmcwRadarSensor::FmcwRadarSensor(
    std::shared_ptr<spdlog::logger> logger,
    rclcpp::Node::SharedPtr node,
    const gz::sim::Entity& vessel_entity,
    const gz::sim::Entity& sensor_entity,
    const std::string& parent_name,
    const std::string& sensor_name)
    : ExteroceptiveSensor(
          logger,
          node,
          vessel_entity,
          sensor_entity,
          parent_name,
          sensor_name)
    , m_node(node)
    , m_radar_id(
          VesselNameFromParent(parent_name) + "/" + SanitizeRosToken(sensor_name))
    , m_azimuth_topic(BuildRadarTopic(parent_name, sensor_name, "azimuths"))
    , m_sensor_entity_id(sensor_entity)
{
}

FmcwRadarSensor::~FmcwRadarSensor() = default;

bool FmcwRadarSensor::CustomSensorLoad(const sdf::Sensor& sensor_sdf)
{
    try {
        const std::string config_path = ResolveRadarConfigPath();

        fmcw_radar::FmcwRadarConfig config =
            fmcw_radar::loadRadarConfig(config_path);

        const std::string profile_name = config.name;
        config.name = m_sensor_name;

        m_logger->info(
            "FmcwRadarSensor [{}]: configuration \"{}\" from {}",
            m_sensor_name,
            profile_name,
            config_path);

        if (const auto sensor_element = sensor_sdf.Element();
            sensor_element && sensor_element->HasElement("fmcw")) {
            m_logger->warn(
                "FmcwRadarSensor [{}]: the <fmcw> block in the model SDF is "
                "ignored; the radar is configured in {}",
                m_sensor_name,
                config_path);
        }

        m_max_range_m = config.maxRangeM;

        LoadExteroceptiveParams(sensor_sdf);

        m_radar_model = std::make_unique<fmcw_radar::FmcwRadar>(config);

        const auto& loaded = m_radar_model->config();

        m_intensity_mapping =
            std::make_unique<fmcw_radar::IntensityMapping>(loaded.intensityMapping);

        const double noise_floor_w = m_radar_model->noiseFloorW();

        m_noise_floor_db = noise_floor_w > 0.0
                               ? 10.0 * std::log10(noise_floor_w)
                               : std::numeric_limits<double>::quiet_NaN();

        m_logger->info(
            "FmcwRadarSensor [{}]: radar library created",
            m_sensor_name);

        m_logger->info(
            "FmcwRadarSensor [{}]: frequency={} Hz, range={} m, "
            "bin={} m, azimuths={}, rotation={} Hz",
            m_sensor_name,
            loaded.carrierFrequencyHz,
            loaded.maxRangeM,
            loaded.rangeBinSizeM,
            loaded.azimuthCount,
            loaded.rotationRateHz);

        m_logger->info(
            "FmcwRadarSensor [{}]: antenna={}, beam={} x {} deg, "
            "scattering={}, RCS={} m^2, "
            "samples={}x{} over +-{} x +-{} deg",
            m_sensor_name,
            loaded.antennaModel,
            loaded.horizontalBeamwidthDeg,
            loaded.verticalBeamwidthDeg,
            loaded.scatteringModel,
            loaded.constantRcsM2,
            loaded.horizontalSamples,
            loaded.verticalSamples,
            loaded.horizontalSampleSpanDeg,
            loaded.verticalSampleSpanDeg);

        m_logger->info(
            "FmcwRadarSensor [{}]: measurement={}, phase={}, accumulation={}, "
            "psf={}",
            m_sensor_name,
            loaded.measurement.model,
            loaded.measurement.phase,
            loaded.measurement.accumulation,
            loaded.measurement.psf);

        if (loaded.clutter.model == "none") {
            m_logger->info("FmcwRadarSensor [{}]: clutter=none", m_sensor_name);
        } else {
            m_logger->info(
                "FmcwRadarSensor [{}]: clutter={}, sea_state={}, pol={}, "
                "wind_from={} deg, distribution={}, k_shape={}, texture={} m "
                "drifting {} m/s, sigma0 offset {} dB, sea surface z={} m",
                m_sensor_name,
                loaded.clutter.model,
                loaded.clutter.seaState,
                loaded.clutter.polarisation,
                loaded.clutter.windFromDeg,
                loaded.clutter.distribution,
                loaded.clutter.kShape,
                loaded.clutter.textureCellM,
                loaded.clutter.textureDriftMps,
                loaded.clutter.sigma0OffsetDb,
                loaded.clutter.seaSurfaceZM);
        }

        if (loaded.weather.enabled) {
            m_logger->info(
                "FmcwRadarSensor [{}]: weather on: gas {} dB/km, rain {} mm/h "
                "(k {}, alpha {}), fog {} g/m^3 at {} C -> {:.3f} dB/km one way",
                m_sensor_name,
                loaded.weather.gasDbPerKm,
                loaded.weather.rainRateMmH,
                loaded.weather.rainK,
                loaded.weather.rainAlpha,
                loaded.weather.fogLiquidWaterGM3,
                loaded.weather.fogTemperatureC,
                fmcw_radar::weather::attenuationDbPerKm(loaded));
        } else {
            m_logger->info("FmcwRadarSensor [{}]: weather=off", m_sensor_name);
        }

        if (loaded.scatteringModel == "aspect_rcs") {
            m_logger->info(
                "FmcwRadarSensor [{}]: aspect_rcs: default table {} rows, {} model "
                "table(s); bow = model +X (assumption)",
                m_sensor_name,
                loaded.aspectRcs.defaultTable.size(),
                loaded.aspectRcs.models.size());
        }

        if (loaded.multipath.enabled) {
            m_logger->info(
                "FmcwRadarSensor [{}]: multipath on: max_bounces {}, object reflection "
                "{}, sea_mirror {} (rms {} m, eps {} - j{}, pol {}); each segment "
                "capped at max_range_m by this adapter",
                m_sensor_name,
                loaded.multipath.maxBounces,
                loaded.multipath.objectReflectionPower,
                loaded.multipath.seaMirror,
                loaded.multipath.seaRmsHeightM,
                loaded.multipath.seaPermittivityRe,
                loaded.multipath.seaPermittivityIm,
                loaded.multipath.polarisation);
        } else {
            m_logger->info("FmcwRadarSensor [{}]: multipath=off", m_sensor_name);
        }

        if (loaded.doppler.enabled) {
            m_logger->info(
                "FmcwRadarSensor [{}]: doppler range bias on: sweep {}, chirp {} s, "
                "bandwidth {} Hz -> {:.3f} m per m/s (moving away)",
                m_sensor_name,
                loaded.doppler.sweep,
                loaded.doppler.chirpDurationS,
                loaded.doppler.bandwidthHz,
                fmcw_radar::DopplerRangeBias(loaded).metresPerMps());
        } else {
            m_logger->info("FmcwRadarSensor [{}]: doppler=off", m_sensor_name);
        }

        m_logger->info(
            "FmcwRadarSensor [{}]: Pt={} W, gain={} (EIRP {:.3f} W), noise={} "
            "floor={:.1f} dBW, intensity {} dB/count from {} dBW",
            m_sensor_name,
            loaded.transmitPowerW,
            loaded.boresightGainLinear,
            loaded.transmitPowerW * loaded.boresightGainLinear,
            loaded.noise.model,
            m_noise_floor_db,
            loaded.intensityMapping.dbPerCount,
            loaded.intensityMapping.dbOffset);

        if (!m_node) {
            throw std::runtime_error(
                "ROS 2 node is unavailable for the PPI publisher");
        }

        /*
         * One message per azimuth: 800 per second at 400 azimuths x 2 Hz,
         * in bursts of one physics step. Reliable delivery (the real MAS10
         * streams over TCP) with a full rotation of history, so readers
         * get every azimuth instead of silently losing parts of a burst.
         */
        m_azimuth_publisher =
            m_node->create_publisher<lotusim_sensor_msgs::msg::RadarAzimuth>(
                m_azimuth_topic,
                rclcpp::QoS(rclcpp::KeepLast(loaded.azimuthCount)).reliable());

        m_logger->info(
            "FmcwRadarSensor [{}]: publishing azimuths on [{}]",
            m_sensor_name,
            m_azimuth_topic);

        return true;
    } catch (const std::exception& exception) {
        m_radar_model.reset();

        m_logger->error(
            "FmcwRadarSensor [{}]: failed to create radar: {}",
            m_sensor_name,
            exception.what());

        return false;
    }
}


const FmcwRadarSensor::CollisionGeometry&
FmcwRadarSensor::CachedCollisionGeometry(
    gz::sim::Entity collision_entity,
    gz::sim::Entity owner_model,
    const sdf::Geometry& geometry,
    const gz::sim::EntityComponentManager& ecm)
{
    const auto cached = m_collision_cache.find(collision_entity);

    if (cached != m_collision_cache.end()) {
        return cached->second;
    }

    CollisionGeometry& entry = m_collision_cache[collision_entity];

    entry.objectId = static_cast<std::int64_t>(owner_model);
    entry.collisionId = static_cast<std::int64_t>(collision_entity);

    if (const auto* name = ecm.Component<gz::sim::components::Name>(owner_model)) {
        entry.objectName = name->Data();
    }

    if (const auto* model_sdf =
            ecm.Component<gz::sim::components::ModelSdf>(owner_model)) {
        entry.modelName = ModelNameFromVisuals(model_sdf->Data());
    }

    if (const auto* name =
            ecm.Component<gz::sim::components::Name>(collision_entity)) {
        entry.collisionName = name->Data();
    }

    std::vector<gz::math::Vector3d> vertices;

    if (const sdf::Mesh* mesh_sdf = geometry.MeshShape()) {
        const gz::common::Mesh* mesh = gz::sim::loadMesh(*mesh_sdf);

        if (!mesh) {
            m_logger->warn(
                "FmcwRadarSensor [{}]: unable to load mesh [{}]",
                m_sensor_name,
                mesh_sdf->Uri());

            return entry;
        }

        const gz::math::Vector3d scale = mesh_sdf->Scale();

        for (unsigned int submesh_index = 0;
             submesh_index < mesh->SubMeshCount();
             ++submesh_index) {
            const auto submesh = mesh->SubMeshByIndex(submesh_index).lock();

            if (!submesh ||
                submesh->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES) {
                continue;
            }

            for (unsigned int index = 0; index + 2 < submesh->IndexCount();
                 index += 3) {
                const int index_a = submesh->Index(index);
                const int index_b = submesh->Index(index + 1);
                const int index_c = submesh->Index(index + 2);

                if (index_a < 0 || index_b < 0 || index_c < 0) {
                    continue;
                }

                for (const int vertex_index : {index_a, index_b, index_c}) {
                    const gz::math::Vector3d vertex =
                        submesh->Vertex(static_cast<unsigned int>(vertex_index));

                    vertices.emplace_back(
                        vertex.X() * scale.X(),
                        vertex.Y() * scale.Y(),
                        vertex.Z() * scale.Z());
                }
            }
        }
    } else if (const sdf::Box* box = geometry.BoxShape()) {
        const gz::math::Vector3d half = box->Size() * 0.5;

        const gz::math::Vector3d corners[8] = {
            {-half.X(), -half.Y(), -half.Z()},
            {half.X(), -half.Y(), -half.Z()},
            {half.X(), half.Y(), -half.Z()},
            {-half.X(), half.Y(), -half.Z()},
            {-half.X(), -half.Y(), half.Z()},
            {half.X(), -half.Y(), half.Z()},
            {half.X(), half.Y(), half.Z()},
            {-half.X(), half.Y(), half.Z()}};

        const int faces[12][3] = {
            {0, 2, 1},
            {0, 3, 2},
            {4, 5, 6},
            {4, 6, 7},
            {0, 1, 5},
            {0, 5, 4},
            {1, 2, 6},
            {1, 6, 5},
            {2, 3, 7},
            {2, 7, 6},
            {3, 0, 4},
            {3, 4, 7}};

        for (const auto& face : faces) {
            for (const int vertex_index : face) {
                vertices.push_back(corners[vertex_index]);
            }
        }
    } else {
        m_logger->warn(
            "FmcwRadarSensor [{}]: collision [{}] of [{}] is not a box or "
            "mesh; it is invisible to the radar",
            m_sensor_name,
            entry.collisionName,
            entry.objectName);
    }

    if (geometry.MeshShape() != nullptr && !vertices.empty()) {
        const SurfaceCheck check = CheckClosedSurface(vertices);

        if (check.openEdges > 0 || check.nonManifoldEdges > 0) {
            m_logger->warn(
                "FmcwRadarSensor [{}]: mesh [{}] of [{}] is not closed: "
                "{} open and {} non-manifold edges out of {}. Rays can pass "
                "through holes without a return.",
                m_sensor_name,
                geometry.MeshShape()->Uri(),
                entry.objectName,
                check.openEdges,
                check.nonManifoldEdges,
                check.edges);
        }
    }

    for (std::size_t i = 0; i + 2 < vertices.size(); i += 3) {
        const gz::math::Vector3d& a = vertices[i];
        const gz::math::Vector3d& b = vertices[i + 1];
        const gz::math::Vector3d& c = vertices[i + 2];

        gz::math::Vector3d normal = (b - a).Cross(c - a);
        const double normal_length = normal.Length();

        if (normal_length <= kIntersectionEpsilon) {
            continue;
        }

        Triangle triangle;
        triangle.a = a;
        triangle.b = b;
        triangle.c = c;
        triangle.normal = normal / normal_length;
        triangle.boundsMin = ComponentMinimum(a, ComponentMinimum(b, c));
        triangle.boundsMax = ComponentMaximum(a, ComponentMaximum(b, c));
        triangle.centroid = (a + b + c) / 3.0;

        entry.triangles.push_back(triangle);
    }

    BuildBvh(entry);

    return entry;
}

void FmcwRadarSensor::BuildBvh(CollisionGeometry& geometry)
{
    geometry.bvhNodes.clear();
    geometry.bvhRoot = -1;

    if (geometry.triangles.empty()) {
        return;
    }

    geometry.bvhNodes.reserve(geometry.triangles.size() * 2);
    geometry.bvhRoot = BuildBvhNode(
        geometry.triangles,
        geometry.bvhNodes,
        0,
        geometry.triangles.size());

    const BvhNode& root = geometry.bvhNodes[static_cast<std::size_t>(geometry.bvhRoot)];
    geometry.boundsCentre = (root.boundsMin + root.boundsMax) * 0.5;
    geometry.boundsRadius = (root.boundsMax - root.boundsMin).Length() * 0.5;
}

int FmcwRadarSensor::BuildBvhNode(
    std::vector<Triangle>& triangles,
    std::vector<BvhNode>& nodes,
    std::size_t start,
    std::size_t count)
{
    BvhNode node;
    node.start = start;
    node.count = count;

    node.boundsMin = {
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity()};

    node.boundsMax = {
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()};

    gz::math::Vector3d centroid_min = node.boundsMin;
    gz::math::Vector3d centroid_max = node.boundsMax;

    for (std::size_t i = start; i < start + count; ++i) {
        node.boundsMin = ComponentMinimum(node.boundsMin, triangles[i].boundsMin);
        node.boundsMax = ComponentMaximum(node.boundsMax, triangles[i].boundsMax);
        centroid_min = ComponentMinimum(centroid_min, triangles[i].centroid);
        centroid_max = ComponentMaximum(centroid_max, triangles[i].centroid);
    }

    const int node_index = static_cast<int>(nodes.size());

    nodes.push_back(node);

    if (count <= kBvhLeafSize) {
        return node_index;
    }

    const gz::math::Vector3d extent = centroid_max - centroid_min;

    int split_axis = 0;

    if (extent.Y() > extent.X()) {
        split_axis = 1;
    }

    if (extent.Z() > AxisValue(extent, split_axis)) {
        split_axis = 2;
    }

    if (AxisValue(extent, split_axis) <= kIntersectionEpsilon) {
        return node_index;
    }

    const std::size_t middle = start + count / 2;

    std::nth_element(
        triangles.begin() + static_cast<std::ptrdiff_t>(start),
        triangles.begin() + static_cast<std::ptrdiff_t>(middle),
        triangles.begin() + static_cast<std::ptrdiff_t>(start + count),
        [split_axis](const Triangle& a, const Triangle& b) {
            return AxisValue(a.centroid, split_axis) <
                   AxisValue(b.centroid, split_axis);
        });

    const int left = BuildBvhNode(triangles, nodes, start, middle - start);
    const int right = BuildBvhNode(triangles, nodes, middle, start + count - middle);

    nodes[static_cast<std::size_t>(node_index)].left = left;
    nodes[static_cast<std::size_t>(node_index)].right = right;
    nodes[static_cast<std::size_t>(node_index)].count = 0;

    return node_index;
}

void FmcwRadarSensor::ForgetRemovedCollisions(
    const gz::sim::EntityComponentManager& ecm)
{
    for (auto it = m_collision_cache.begin(); it != m_collision_cache.end();) {
        if (ecm.HasEntity(it->first)) {
            ++it;
        } else {
            it = m_collision_cache.erase(it);
        }
    }
}

void FmcwRadarSensor::RefreshSceneInstances(
    const gz::sim::EntityComponentManager& ecm)
{
    RefreshExteroceptiveScope(ecm);

    m_instances.clear();
    m_collision_count = 0;
    m_triangle_count = 0;

    const gz::math::Pose3d sensor_world_pose = SensorWorldPose();

    /*
     * FMCW radar frame (+X right, +Y up, -Z forward) to Gazebo
     * sensor frame (+X forward, +Y left, +Z up):
     *
     *   g = C f,   gx = -fz,  gy = -fx,  gz = fy
     */
    const gz::math::Matrix3d radar_to_sensor(0, 0, -1, -1, 0, 0, 0, 1, 0);

    const gz::math::Matrix3d radar_to_world =
        gz::math::Matrix3d(sensor_world_pose.Rot()) * radar_to_sensor;

    const gz::math::Matrix3d world_to_radar = radar_to_world.Transposed();

    /*
     * EXT-DOPPLER: velocities relative to the radar's own (inertial)
     * velocity. The platform's rotation does not change ranges, so no
     * rotating-frame term is needed for the radial speed.
     */
    const bool track_motion = m_radar_model && m_radar_model->config().doppler.enabled;
    std::unordered_map<gz::sim::Entity, WorldMotion> model_motion;

    // EXT-ASPECT: bow = model +X (Gazebo convention; ASSUMPTION per mesh).
    const bool track_aspect =
        m_radar_model && m_radar_model->config().scatteringModel == "aspect_rcs";
    gz::math::Vector3d radar_velocity;

    if (track_motion) {
        const WorldMotion platform = ModelWorldMotion(
            gz::sim::topLevelModel(m_vessel_entity, ecm), ecm);
        radar_velocity = platform.linear +
                         platform.angular.Cross(sensor_world_pose.Pos() - platform.origin);
    }

    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity& collision_entity,
            const gz::sim::components::Collision*,
            const gz::sim::components::Geometry* geometry_component) -> bool {
            const gz::sim::Entity owner_model =
                gz::sim::topLevelModel(collision_entity, ecm);

            // The platform carrying this radar is never in scope.
            if (!IsModelInScope(owner_model)) {
                return true;
            }

            ++m_collision_count;

            const CollisionGeometry& geometry = CachedCollisionGeometry(
                collision_entity,
                owner_model,
                geometry_component->Data(),
                ecm);

            if (geometry.bvhRoot < 0) {
                return true;
            }

            const gz::math::Pose3d collision_world_pose =
                gz::sim::worldPose(collision_entity, ecm);

            const gz::math::Matrix3d world_to_local =
                gz::math::Matrix3d(collision_world_pose.Rot()).Transposed();

            CollisionInstance instance;
            instance.geometry = &geometry;
            instance.rotation = world_to_local * radar_to_world;
            instance.translation =
                world_to_local * (sensor_world_pose.Pos() - collision_world_pose.Pos());

            // Inverse of a rigid transform: radar = R^T (local - t).
            instance.centreRadar = instance.rotation.Transposed() *
                                   (geometry.boundsCentre - instance.translation);
            instance.radius = geometry.boundsRadius;

            if (track_motion) {
                auto motion = model_motion.find(owner_model);
                if (motion == model_motion.end()) {
                    motion = model_motion
                                 .emplace(owner_model, ModelWorldMotion(owner_model, ecm))
                                 .first;
                }

                instance.linearVelocity =
                    world_to_radar * (motion->second.linear - radar_velocity);
                instance.angularVelocity = world_to_radar * motion->second.angular;
                instance.motionOrigin =
                    world_to_radar * (motion->second.origin - sensor_world_pose.Pos());
            }

            if (track_aspect) {
                const gz::math::Pose3d model_world_pose =
                    gz::sim::worldPose(owner_model, ecm);
                instance.bow = world_to_radar *
                               model_world_pose.Rot().RotateVector(gz::math::Vector3d::UnitX);
                instance.modelOrigin =
                    world_to_radar * (model_world_pose.Pos() - sensor_world_pose.Pos());
            }

            m_instances.push_back(instance);
            m_triangle_count += geometry.triangles.size();


            return true;
        });
}

bool FmcwRadarSensor::RayIntersectsAabb(
    const gz::math::Vector3d& origin,
    const gz::math::Vector3d& direction,
    const gz::math::Vector3d& boundsMin,
    const gz::math::Vector3d& boundsMax,
    double maximumDistance)
{
    double minimum_distance = 0.0;
    double maximum_distance = maximumDistance;

    for (int axis = 0; axis < 3; ++axis) {
        const double ray_origin = AxisValue(origin, axis);

        const double ray_direction = AxisValue(direction, axis);

        const double slab_minimum = AxisValue(boundsMin, axis);

        const double slab_maximum = AxisValue(boundsMax, axis);

        if (std::abs(ray_direction) <= kIntersectionEpsilon) {
            if (ray_origin < slab_minimum || ray_origin > slab_maximum) {
                return false;
            }

            continue;
        }

        const double inverse_direction = 1.0 / ray_direction;

        double near_distance = (slab_minimum - ray_origin) * inverse_direction;

        double far_distance = (slab_maximum - ray_origin) * inverse_direction;

        if (near_distance > far_distance) {
            std::swap(near_distance, far_distance);
        }

        minimum_distance = std::max(minimum_distance, near_distance);

        maximum_distance = std::min(maximum_distance, far_distance);

        if (maximum_distance < minimum_distance) {
            return false;
        }
    }

    return true;
}

bool FmcwRadarSensor::RayIntersectsTriangle(
    const gz::math::Vector3d& origin,
    const gz::math::Vector3d& direction,
    const Triangle& triangle,
    double& distance)
{
    const gz::math::Vector3d edge_1 = triangle.b - triangle.a;

    const gz::math::Vector3d edge_2 = triangle.c - triangle.a;

    const gz::math::Vector3d cross = direction.Cross(edge_2);

    const double determinant = edge_1.Dot(cross);

    if (std::abs(determinant) <= kIntersectionEpsilon) {
        return false;
    }

    const double inverse_determinant = 1.0 / determinant;

    const gz::math::Vector3d from_a = origin - triangle.a;

    const double u = inverse_determinant * from_a.Dot(cross);

    if (u < 0.0 || u > 1.0) {
        return false;
    }

    const gz::math::Vector3d q = from_a.Cross(edge_1);

    const double v = inverse_determinant * direction.Dot(q);

    if (v < 0.0 || (u + v) > 1.0) {
        return false;
    }

    distance = inverse_determinant * edge_2.Dot(q);

    return distance > kIntersectionEpsilon;
}

bool FmcwRadarSensor::TraceOne(
    const fmcw_radar::Ray& ray,
    fmcw_radar::SurfaceHit& hit) const
{
    if (m_instances.empty()) {
        return false;
    }

    const gz::math::Vector3d origin(ray.origin.x, ray.origin.y, ray.origin.z);

    gz::math::Vector3d direction(ray.direction.x, ray.direction.y, ray.direction.z);

    const double direction_length = direction.Length();

    if (direction_length <= kIntersectionEpsilon) {
        return false;
    }

    direction = direction / direction_length;

    double maximum_distance = m_max_range_m;

    if (ray.maxRangeM > 0.0) {
        maximum_distance = std::min(maximum_distance, ray.maxRangeM);
    }

    double nearest_distance = maximum_distance;

    const CollisionInstance* nearest_instance = nullptr;
    const Triangle* nearest_triangle = nullptr;

    thread_local std::vector<int> stack;

    for (const CollisionInstance& instance : m_instances) {
        /*
         * Bounding-sphere cull in the radar frame: skip collisions the
         * ray cannot reach before the nearest hit found so far.
         */
        const gz::math::Vector3d to_centre = instance.centreRadar - origin;
        const double along = to_centre.Dot(direction);
        const double miss_squared = to_centre.SquaredLength() - along * along;

        if (miss_squared > instance.radius * instance.radius ||
            along + instance.radius < 0.0 ||
            along - instance.radius > nearest_distance) {
            continue;
        }

        // Rigid transform, so distances are preserved in the local frame.
        const gz::math::Vector3d local_origin =
            instance.rotation * origin + instance.translation;
        const gz::math::Vector3d local_direction = instance.rotation * direction;

        const CollisionGeometry& geometry = *instance.geometry;

        stack.clear();
        stack.push_back(geometry.bvhRoot);

        while (!stack.empty()) {
            const int node_index = stack.back();
            stack.pop_back();

            const BvhNode& node =
                geometry.bvhNodes[static_cast<std::size_t>(node_index)];

            if (!RayIntersectsAabb(
                    local_origin,
                    local_direction,
                    node.boundsMin,
                    node.boundsMax,
                    nearest_distance)) {
                continue;
            }

            if (node.IsLeaf()) {
                for (std::size_t i = node.start; i < node.start + node.count; ++i) {
                    double candidate_distance = 0.0;

                    if (RayIntersectsTriangle(
                            local_origin,
                            local_direction,
                            geometry.triangles[i],
                            candidate_distance) &&
                        candidate_distance < nearest_distance) {
                        nearest_distance = candidate_distance;
                        nearest_instance = &instance;
                        nearest_triangle = &geometry.triangles[i];
                    }
                }

                continue;
            }

            if (node.left >= 0) {
                stack.push_back(node.left);
            }

            if (node.right >= 0) {
                stack.push_back(node.right);
            }
        }
    }

    if (!nearest_triangle) {
        return false;
    }

    // Normal back into the radar frame, facing the radar.
    gz::math::Vector3d hit_normal =
        nearest_instance->rotation.Transposed() * nearest_triangle->normal;

    if (hit_normal.Dot(direction) > 0.0) {
        hit_normal = hit_normal * -1.0;
    }

    const gz::math::Vector3d hit_position = origin + direction * nearest_distance;

    hit = {};
    hit.distanceM = nearest_distance;
    hit.position = {hit_position.X(), hit_position.Y(), hit_position.Z()};
    hit.normal = {hit_normal.X(), hit_normal.Y(), hit_normal.Z()};

    const gz::math::Vector3d hit_velocity =
        nearest_instance->linearVelocity +
        nearest_instance->angularVelocity.Cross(
            hit_position - nearest_instance->motionOrigin);
    hit.velocity = {hit_velocity.X(), hit_velocity.Y(), hit_velocity.Z()};

    const gz::math::Vector3d& bow = nearest_instance->bow;
    const gz::math::Vector3d& model_origin = nearest_instance->modelOrigin;
    hit.modelForward = {bow.X(), bow.Y(), bow.Z()};
    hit.modelPosition = {model_origin.X(), model_origin.Y(), model_origin.Z()};

    const CollisionGeometry& source = *nearest_instance->geometry;

    hit.objectId = source.objectId;
    hit.objectName = source.objectName;
    hit.modelId = source.modelId;
    hit.modelName = source.modelName;
    hit.collisionId = source.collisionId;
    hit.collisionName = source.collisionName;
    hit.materialId = source.materialId;
    hit.materialName = source.materialName;

    return true;
}

bool FmcwRadarSensor::traceNearest(
    const fmcw_radar::Ray& ray,
    fmcw_radar::SurfaceHit& hit) const
{
    return TraceOne(ray, hit);
}

std::vector<fmcw_radar::TargetBound> FmcwRadarSensor::targetBounds() const
{
    std::vector<fmcw_radar::TargetBound> bounds;
    bounds.reserve(m_instances.size());

    for (const CollisionInstance& instance : m_instances) {
        // Wholly beyond the radar's range: no ray could return from it.
        if (instance.centreRadar.Length() - instance.radius > m_max_range_m) {
            continue;
        }

        bounds.push_back(
            {{instance.centreRadar.X(), instance.centreRadar.Y(), instance.centreRadar.Z()},
             instance.radius});
    }

    return bounds;
}

std::vector<fmcw_radar::RayTraceResult> FmcwRadarSensor::traceNearestBatch(
    const std::vector<fmcw_radar::Ray>& rays) const
{
    std::vector<fmcw_radar::RayTraceResult> results;
    results.resize(rays.size());

    if (rays.empty() || m_instances.empty()) {
        return results;
    }

    const auto process_range = [this, &rays, &results](
                                   std::size_t begin,
                                   std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) {
            results[i].hit = TraceOne(rays[i], results[i].surfaceHit);
        }
    };

    /*
     * A per-step batch is one or two azimuths (~550-1100 rays), which
     * is cheaper to trace inline than to hand to new threads. Only
     * large batches (e.g. catching up after a slow step) go parallel.
     */
    constexpr std::size_t kParallelRayThreshold = 16384;

    std::size_t worker_count =
        static_cast<std::size_t>(std::thread::hardware_concurrency());

    if (rays.size() < kParallelRayThreshold || worker_count <= 1) {
        process_range(0, rays.size());
        return results;
    }

    worker_count = std::min(worker_count, rays.size());

    std::vector<std::thread> workers;
    workers.reserve(worker_count);

    const std::size_t chunk_size = (rays.size() + worker_count - 1) / worker_count;

    for (std::size_t worker = 0; worker < worker_count; ++worker) {
        const std::size_t begin = worker * chunk_size;
        const std::size_t end = std::min(begin + chunk_size, rays.size());

        if (begin >= end) {
            break;
        }

        workers.emplace_back(process_range, begin, end);
    }

    for (std::thread& worker : workers) {
        worker.join();
    }

    return results;
}

void FmcwRadarSensor::PublishAzimuth(const fmcw_radar::AzimuthProfile& profile)
{
    if (!m_azimuth_publisher || !m_radar_model) {
        return;
    }

    const auto& config = m_radar_model->config();

    lotusim_sensor_msgs::msg::RadarAzimuth message;

    const double stamp_s = std::max(0.0, profile.timestampSeconds);
    const double whole_s = std::floor(stamp_s);

    message.header.stamp.sec = static_cast<std::int32_t>(whole_s);
    message.header.stamp.nanosec = std::min<std::uint32_t>(
        999999999u,
        static_cast<std::uint32_t>(std::llround((stamp_s - whole_s) * 1e9)));
    message.header.frame_id = m_radar_id;

    message.radar_id = m_radar_id;
    message.rotation_index = m_rotation_index;
    message.azimuth_index = static_cast<std::uint32_t>(profile.azimuthIndex);
    message.azimuth_count = static_cast<std::uint32_t>(config.azimuthCount);
    message.azimuth_rad = static_cast<float>(profile.azimuthRad);
    message.range_bin_m = static_cast<float>(config.rangeBinSizeM);
    message.range_bin_count = static_cast<std::uint32_t>(profile.bins.size());
    message.rotation_rate_hz = static_cast<float>(config.rotationRateHz);

    if (m_intensity_mapping) {
        m_intensity_mapping->toCounts(profile.bins, message.intensity);
    }

    message.intensity_db_per_count =
        static_cast<float>(config.intensityMapping.dbPerCount);
    message.intensity_db_offset = static_cast<float>(config.intensityMapping.dbOffset);
    message.noise_floor_db = static_cast<float>(m_noise_floor_db);

    m_azimuth_publisher->publish(std::move(message));
}

void FmcwRadarSensor::LogRotation()
{
    const RotationTiming& timing = m_rotation_timing;

    /*
     * Per-stage cost of one full rotation (spec PERF-2). Every rotation
     * at debug level, every 10th at info level. Budget for real time is
     * one rotation period (500 ms at 2 Hz) per radar.
     */
    const auto level = (m_rotation_index % 10 == 0) ? spdlog::level::info
                                                    : spdlog::level::debug;

    m_logger->log(
        level,
        "FmcwRadarSensor [{}]: rotation {} | collisions={} triangles={} hits={} "
        "| steps={} | height above sea={:.2f} m | ms: scene={:.1f} scan={:.1f} "
        "(intersect={:.1f} measure={:.1f} clutter={:.1f}) publish={:.1f} "
        "total={:.1f}",
        m_sensor_name,
        m_rotation_index,
        m_collision_count,
        m_triangle_count,
        timing.hits,
        timing.updates,
        timing.seaHeightM,
        timing.sceneMs,
        timing.scanMs,
        timing.intersectionMs,
        timing.measurementMs,
        timing.clutterMs,
        timing.publishMs,
        timing.sceneMs + timing.scanMs + timing.publishMs);

    m_rotation_timing = {};
}

bool FmcwRadarSensor::UpdateSensor(
    const gz::sim::UpdateInfo& info,
    const gz::sim::EntityComponentManager& ecm)
{
    if (!m_radar_model || !m_is_on) {
        return false;
    }

    using Milliseconds = std::chrono::duration<double, std::milli>;

    const auto& config = m_radar_model->config();

    const double now_s = std::chrono::duration<double>(info.simTime).count();
    const double rotation_period_s = 1.0 / config.rotationRateHz;
    const double azimuth_period_s =
        rotation_period_s / static_cast<double>(config.azimuthCount);

    if (!m_rotation_started) {
        m_rotation_started = true;
        m_rotation_start_s = now_s;
        m_next_azimuth = 0;
        m_rotation_index = 0;
    }

    /*
     * If the simulation jumped more than a rotation ahead (e.g. a very
     * slow step), restart the rotation at the current time instead of
     * replaying stale azimuths against present geometry.
     */
    const double next_due_s =
        m_rotation_start_s + static_cast<double>(m_next_azimuth) * azimuth_period_s;

    if (now_s - next_due_s > rotation_period_s) {
        m_logger->warn(
            "FmcwRadarSensor [{}]: {:.3f} s behind schedule, skipping to a new "
            "rotation",
            m_sensor_name,
            now_s - next_due_s);

        m_rotation_start_s = now_s;
        m_next_azimuth = 0;
        ++m_rotation_index;
        m_rotation_timing = {};
    }

    bool scene_ready = false;
    bool measured = false;

    while (true) {
        /*
         * Azimuth k is due once t_k = start + k * period has been reached.
         * The small tolerance keeps azimuths that land exactly on a
         * step boundary from slipping to the next step.
         */
        const double elapsed_s = now_s - m_rotation_start_s;
        const auto due_end = std::min<std::size_t>(
            config.azimuthCount,
            static_cast<std::size_t>(std::floor(elapsed_s / azimuth_period_s + 1e-6)) + 1);

        if (due_end <= m_next_azimuth) {
            break;
        }

        if (!scene_ready) {
            const auto scene_start = std::chrono::steady_clock::now();

            if (m_next_azimuth == 0) {
                ForgetRemovedCollisions(ecm);
            }

            RefreshSceneInstances(ecm);

            m_rotation_timing.sceneMs +=
                Milliseconds(std::chrono::steady_clock::now() - scene_start).count();
            ++m_rotation_timing.updates;

            if (m_instances.empty() && !m_warned_empty_scene) {
                m_logger->warn(
                    "FmcwRadarSensor [{}]: no target geometry in scope. "
                    "The radar platform is intentionally excluded.",
                    m_sensor_name);
            }

            m_warned_empty_scene = m_instances.empty();
            scene_ready = true;
        }

        /*
         * The scene is traced in the radar frame (identity pose); the sea
         * clutter needs where that frame sits over the sea. The sensor
         * world pose was refreshed with the scene above.
         */
        const gz::math::Pose3d& sensor_world_pose = SensorWorldPose();

        fmcw_radar::SeaGeometry sea;
        sea.radarHeightM =
            sensor_world_pose.Pos().Z() - config.clutter.seaSurfaceZM;
        sea.worldXM = sensor_world_pose.Pos().X();
        sea.worldYM = sensor_world_pose.Pos().Y();
        sea.worldYawRad = sensor_world_pose.Rot().Yaw();

        const fmcw_radar::RadarFrame frame = m_radar_model->scanAzimuths(
            *this,
            fmcw_radar::RadarPose{},
            m_rotation_start_s,
            m_next_azimuth,
            due_end - m_next_azimuth,
            sea);

        m_rotation_timing.clutterMs += frame.timing.clutterMs;
        m_rotation_timing.seaHeightM = sea.radarHeightM;

        m_rotation_timing.scanMs += frame.timing.totalMs;
        m_rotation_timing.intersectionMs += frame.timing.intersectionMs;
        m_rotation_timing.measurementMs += frame.timing.measurementMs;
        m_rotation_timing.hits += frame.timing.hitCount;

        const auto publish_start = std::chrono::steady_clock::now();

        for (const fmcw_radar::AzimuthProfile& profile : frame.profiles) {
            PublishAzimuth(profile);
        }

        m_rotation_timing.publishMs +=
            Milliseconds(std::chrono::steady_clock::now() - publish_start).count();

        measured = true;
        m_next_azimuth = due_end;

        if (m_next_azimuth == config.azimuthCount) {
            LogRotation();

            m_rotation_start_s += rotation_period_s;
            m_next_azimuth = 0;
            ++m_rotation_index;
        }
    }

    if (measured) {
        m_last_measurement_time = info.simTime;
    }

    return measured;
}

}  // namespace lotusim::sensor
