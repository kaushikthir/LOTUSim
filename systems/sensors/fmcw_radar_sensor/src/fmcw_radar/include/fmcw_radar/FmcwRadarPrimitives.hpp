#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include <string>

namespace fmcw_radar {

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    Vec3 operator+(const Vec3& other) const
    {
        return {x + other.x, y + other.y, z + other.z};
    }

    Vec3 operator-(const Vec3& other) const
    {
        return {x - other.x, y - other.y, z - other.z};
    }

    Vec3 operator*(double scalar) const
    {
        return {x * scalar, y * scalar, z * scalar};
    }

    Vec3 operator-() const
    {
        return {-x, -y, -z};
    }
};

struct Ray {
    Vec3 origin;
    Vec3 direction;
    double maxRangeM{0.0};
};

struct SurfaceHit {
    double distanceM{0.0};

    Vec3 position;
    Vec3 normal;

    std::int64_t objectId{-1};
    std::string objectName;

    std::int64_t modelId{-1};
    std::string modelName;

    std::int64_t collisionId{-1};
    std::string collisionName;

    std::int32_t materialId{-1};
    std::string materialName;

    /*
     * Velocity of the hit point relative to the radar, in the radar
     * frame [m/s] (EXT-DOPPLER). 0 when the scene does not know it.
     */
    Vec3 velocity;

    /*
     * Unit bow direction of the hit model in the radar frame
     * (EXT-ASPECT). 0 when the scene does not know it.
     */
    Vec3 modelForward;

    /*
     * Position of the hit model's origin in the radar frame [m]
     * (EXT-ASPECT: the aspect is taken from here, the same for every
     * ray on the vessel). 0 when the scene does not know it.
     */
    Vec3 modelPosition;
};
/*
 * Result for one ray in a batched scene query.
 */
struct RayTraceResult {
    bool hit{false};
    SurfaceHit surfaceHit;
};

struct RadarPose {
    Vec3 position;

    double yawRad{0.0};
    double pitchRad{0.0};
    double rollRad{0.0};
};

/*
 * Where the radar sits relative to the sea, for sea clutter.
 * The world frame is x east, y north; yaw is the world direction of
 * the platform bow (azimuth 0), counter-clockwise from +x.
 */
struct SeaGeometry {
    // Radar phase centre above the mean sea surface [m]; 0 = no clutter.
    double radarHeightM{0.0};

    // Radar position on the sea surface; keeps the clutter pattern
    // fixed to the sea while the platform moves.
    double worldXM{0.0};
    double worldYM{0.0};
    double worldYawRad{0.0};
};

/*
 * One numerical sample used to represent
 * the continuous antenna response.
 *
 * This is NOT a physical electromagnetic wave.
 */
struct BeamSample {
    double azimuthOffsetRad{0.0};
    double elevationOffsetRad{0.0};

    /*
     * Numerical integration weight, normalised so the weights of all
     * samples sum to 1 (used by the constant-RCS model).
     */
    double weight{1.0};

    /*
     * Solid angle this sample represents [sr]
     * (delta_azimuth * delta_elevation * cos(elevation)).
     */
    double solidAngleSr{0.0};
};

struct AzimuthProfile {
    std::size_t azimuthIndex{0};
    double timestampSeconds{0.0};
    double azimuthRad{0.0};
    std::vector<double> bins;
};

/*
 * Wall-clock cost of each pipeline stage for one scan.
 */
struct ScanTiming {
    double rayGenerationMs{0.0};
    double intersectionMs{0.0};
    double returnPowerMs{0.0};
    double measurementMs{0.0};
    double noiseMs{0.0};
    double clutterMs{0.0};
    double totalMs{0.0};
    std::size_t rayCount{0};
    std::size_t hitCount{0};
};

struct RadarFrame {
    double startTimestampSeconds{0.0};
    std::vector<AzimuthProfile> profiles;
    ScanTiming timing;
};

}  // namespace fmcw_radar
