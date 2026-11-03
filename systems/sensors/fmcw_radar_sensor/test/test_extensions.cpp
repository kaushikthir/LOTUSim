/*
 * Unit tests for the path and target extensions added 2026-11:
 * EXT-WEATHER, EXT-DOPPLER, EXT-ASPECT, EXT-MPATH.
 *
 * Radar frame: +X right, +Y up, -Z forward (azimuth 0 = boresight).
 */
#include <gtest/gtest.h>

#include <cmath>
#include <numeric>
#include <string>
#include <stdexcept>
#include <vector>

#include "BoxScene.hpp"
#include "fmcw_radar/antenna/ConstantAntennaPattern.hpp"
#include "fmcw_radar/clutter/SeaClutter.hpp"
#include "fmcw_radar/fmcw_radar.hpp"
#include "fmcw_radar/propagation/AtmosphericPropagation.hpp"
#include "fmcw_radar/propagation/FreeSpacePropagation.hpp"
#include "fmcw_radar/scattering/AspectRcsScatter.hpp"
#include "fmcw_radar/signal/DopplerRangeBias.hpp"

namespace {

using namespace fmcw_radar;
using fmcw_radar::test::Box;
using fmcw_radar::test::BoxScene;

double framePower(const RadarFrame& frame)
{
    double total = 0.0;
    for (const AzimuthProfile& profile : frame.profiles) {
        total += std::accumulate(profile.bins.begin(), profile.bins.end(), 0.0);
    }
    return total;
}

double profilePowerOf(const AzimuthProfile& profile)
{
    return std::accumulate(profile.bins.begin(), profile.bins.end(), 0.0);
}

// MAS10-like settings: tabulated antenna, SURF, targeted rays, direct cells.
FmcwRadarConfig mas10Config()
{
    FmcwRadarConfig config;
    config.carrierFrequencyHz = 76.5e9;
    config.antennaModel = "mas10_estimated";
    config.scatteringModel = "surf";
    config.samplingMode = "targeted";
    config.horizontalSampleSpanDeg = 2.7;
    config.verticalSampleSpanDeg = 8.0;
    config.horizontalSamples = 55;
    config.verticalSamples = 81;
    return config;
}

// Boresight azimuth only.
RadarFrame scanBoresight(const FmcwRadarConfig& config, const std::vector<Box>& boxes)
{
    const FmcwRadar radar(config);
    const BoxScene scene(boxes);
    return radar.scanAzimuths(scene, RadarPose{}, 0.0, 0, 1);
}

// A 4 m x 4 m plate facing the radar, front face at rangeM.
Box plateAt(double rangeM)
{
    return {{0.0, 0.0, -(rangeM + 0.1)}, {2.0, 2.0, 0.1}, 0.0, 1, "plate"};
}

// ------------------------------------------------------------
// EXT-WEATHER
// ------------------------------------------------------------

TEST(Weather, ZeroWeatherEqualsFreeSpaceExactly)
{
    const FreeSpacePropagation freeSpace;
    const AtmosphericPropagation still(0.0);

    for (double range : {0.5, 10.0, 155.3, 999.9}) {
        EXPECT_EQ(still.oneWayFactor(range, 76.5e9),
                  freeSpace.oneWayFactor(range, 76.5e9));
    }

    // Whole radar: switched on with no gas, rain or fog changes nothing.
    FmcwRadarConfig config = mas10Config();
    const RadarFrame off = scanBoresight(config, {plateAt(300.0)});

    config.weather.enabled = true;
    config.weather.gasDbPerKm = 0.0;
    const RadarFrame on = scanBoresight(config, {plateAt(300.0)});

    EXPECT_GT(framePower(off), 0.0);
    EXPECT_EQ(off.profiles.front().bins, on.profiles.front().bins);
}

TEST(Weather, TwentyMmPerHourRainOverOneKmCosts19Point4DbTwoWay)
{
    // ITU-R P.838-3, 76.5 GHz, horizontal: 1.1253 * 20^0.7188 = 9.69 dB/km.
    EXPECT_NEAR(weather::rainDbPerKm(20.0, 1.1253, 0.7188), 9.693, 0.001);

    FmcwRadarConfig config = mas10Config();
    config.weather.enabled = true;
    config.weather.gasDbPerKm = 0.0;
    config.weather.rainRateMmH = 20.0;

    const AtmosphericPropagation rain(weather::attenuationDbPerKm(config));
    const FreeSpacePropagation freeSpace;

    const double oneWay = rain.oneWayFactor(1000.0, 76.5e9) /
                          freeSpace.oneWayFactor(1000.0, 76.5e9);
    EXPECT_NEAR(-20.0 * std::log10(oneWay), 19.39, 0.01);

    // Whole radar, plate at 500 m: 9.69 dB less.
    const double dry = framePower(scanBoresight(mas10Config(), {plateAt(500.0)}));
    const double wet = framePower(scanBoresight(config, {plateAt(500.0)}));
    EXPECT_NEAR(10.0 * std::log10(dry / wet), 9.693, 0.01);
}

TEST(Weather, FogCoefficientMatchesItuP840)
{
    // Reference values from the itur package (ITU-R P.840).
    EXPECT_NEAR(weather::fogCoefficient(76.5e9, 15.0), 2.896, 0.001);
    EXPECT_NEAR(weather::fogCoefficient(76.5e9, 25.0), 2.486, 0.001);

    FmcwRadarConfig config = mas10Config();
    config.weather.enabled = true;
    config.weather.gasDbPerKm = 0.35;
    config.weather.fogLiquidWaterGM3 = 0.5;
    EXPECT_NEAR(weather::attenuationDbPerKm(config), 0.35 + 0.5 * 2.896, 0.001);

    config.weather.enabled = false;
    EXPECT_EQ(weather::attenuationDbPerKm(config), 0.0);
}

TEST(Weather, SeaClutterGetsTheSameTwoWayLoss)
{
    FmcwRadarConfig config = mas10Config();
    config.clutter.model = "sea_git";

    const ConstantAntennaPattern antenna;
    const SeaClutter dry(config, antenna);

    config.weather.enabled = true;
    config.weather.gasDbPerKm = 0.0;
    config.weather.rainRateMmH = 20.0;
    const SeaClutter wet(config, antenna);

    const double range = 200.0;
    const double ratio = wet.meanPowerW(range, 4.0, 0.0) / dry.meanPowerW(range, 4.0, 0.0);
    EXPECT_NEAR(-10.0 * std::log10(ratio), 2.0 * 9.693 * 0.2, 0.01);
}

TEST(ConfigValidation, RejectsInvalidWeather)
{
    FmcwRadarConfig config = mas10Config();
    config.weather.enabled = true;

    FmcwRadarConfig bad = config;
    bad.weather.rainRateMmH = -1.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.weather.fogTemperatureC = 90.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    // Invalid values are ignored while weather is off.
    bad.weather.enabled = false;
    EXPECT_NO_THROW(FmcwRadar{bad});
}

// ------------------------------------------------------------
// EXT-DOPPLER
// ------------------------------------------------------------

// Power-weighted mean range of one profile [m].
double centroidM(const AzimuthProfile& profile, double binM)
{
    double weighted = 0.0;
    double total = 0.0;
    for (std::size_t b = 0; b < profile.bins.size(); ++b) {
        weighted += profile.bins[b] * (static_cast<double>(b) + 0.5) * binM;
        total += profile.bins[b];
    }
    return weighted / total;
}

FmcwRadarConfig dopplerConfig(const std::string& sweep)
{
    FmcwRadarConfig config = mas10Config();
    config.doppler.enabled = true;
    config.doppler.sweep = sweep;
    return config;
}

TEST(Doppler, TenMetresPerSecondShiftsAbout6Point4Bins)
{
    // dR = f_c v_r T / B = 76.5e9 * 10 * 1.25e-3 / 967.07e6 = 0.989 m.
    const DopplerRangeBias bias(dopplerConfig("up"));
    EXPECT_NEAR(bias.offsetForRadialSpeedM(10.0), 0.98886, 1e-4);
    EXPECT_NEAR(bias.offsetForRadialSpeedM(10.0) / 0.155, 6.38, 0.01);

    EXPECT_NEAR(DopplerRangeBias(dopplerConfig("down")).offsetForRadialSpeedM(10.0),
                -0.98886, 1e-4);
    EXPECT_EQ(DopplerRangeBias(dopplerConfig("triangle")).offsetForRadialSpeedM(10.0),
              0.0);
}

TEST(Doppler, MovingTargetShiftsInRangeButKeepsItsPower)
{
    // Plate at 300 m moving away (towards -Z) at 10 m/s.
    Box plate = plateAt(300.0);
    plate.velocity = {0.0, 0.0, -10.0};

    const AzimuthProfile still = scanBoresight(mas10Config(), {plate}).profiles.front();
    const AzimuthProfile up = scanBoresight(dopplerConfig("up"), {plate}).profiles.front();
    const AzimuthProfile down = scanBoresight(dopplerConfig("down"), {plate}).profiles.front();
    const AzimuthProfile triangle =
        scanBoresight(dopplerConfig("triangle"), {plate}).profiles.front();

    EXPECT_NEAR(centroidM(up, 0.155) - centroidM(still, 0.155), 0.989, 0.08);
    EXPECT_NEAR(centroidM(down, 0.155) - centroidM(still, 0.155), -0.989, 0.08);
    EXPECT_EQ(triangle.bins, still.bins);

    EXPECT_NEAR(profilePowerOf(up) / profilePowerOf(still), 1.0, 1e-12);
}

TEST(Doppler, CrossingTargetBarelyShifts)
{
    // Moving sideways: radial speed only from the ray's small angle.
    Box plate = plateAt(300.0);
    plate.velocity = {10.0, 0.0, 0.0};

    const AzimuthProfile still = scanBoresight(mas10Config(), {plate}).profiles.front();
    const AzimuthProfile up = scanBoresight(dopplerConfig("up"), {plate}).profiles.front();

    EXPECT_LT(std::abs(centroidM(up, 0.155) - centroidM(still, 0.155)), 0.02);
}

TEST(ConfigValidation, RejectsInvalidDoppler)
{
    FmcwRadarConfig bad = dopplerConfig("sideways");
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = dopplerConfig("up");
    bad.doppler.chirpDurationS = 0.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);
}

// ------------------------------------------------------------
// EXT-ASPECT
// ------------------------------------------------------------

const AspectRcsConfig::Table kShipTable{{0.0, 10.0}, {90.0, 1000.0}, {180.0, 100.0}};

FmcwRadarConfig aspectConfig(const AspectRcsConfig::Table& table)
{
    FmcwRadarConfig config = mas10Config();
    config.scatteringModel = "aspect_rcs";
    config.aspectRcs.defaultTable = table;
    return config;
}

// Cube of side `side` [m] at boresight, front face at `rangeM`, turned yaw.
Box cubeAt(double rangeM, double side, double yawRad, std::int64_t id = 1)
{
    return {{0.0, 0.0, -(rangeM + side / 2)}, {side / 2, side / 2, side / 2},
            yawRad, id, "ship"};
}

TEST(AspectRcs, AspectAngleTableAndMean)
{
    const Vec3 towardsRadar{0.0, 0.0, 1.0};
    EXPECT_NEAR(AspectRcsScatter::aspectDeg({0.0, 0.0, 1.0}, towardsRadar), 0.0, 1e-9);
    EXPECT_NEAR(AspectRcsScatter::aspectDeg({0.0, 0.0, -1.0}, towardsRadar), 180.0, 1e-9);
    EXPECT_NEAR(AspectRcsScatter::aspectDeg({1.0, 0.3, 0.0}, towardsRadar), 90.0, 1e-9);
    EXPECT_LT(AspectRcsScatter::aspectDeg({0.0, 1.0, 0.0}, towardsRadar), 0.0);

    EXPECT_DOUBLE_EQ(AspectRcsScatter::interpolate(kShipTable, 45.0), 505.0);
    EXPECT_DOUBLE_EQ(AspectRcsScatter::interpolate(kShipTable, 135.0), 550.0);
    EXPECT_DOUBLE_EQ(AspectRcsScatter::interpolate({{30.0, 5.0}, {60.0, 7.0}}, 10.0), 5.0);

    // (10 + 1000) / 2 * 90 + (1000 + 100) / 2 * 90, over 180 deg.
    EXPECT_DOUBLE_EQ(AspectRcsScatter::mean(kShipTable), 527.5);
}

TEST(AspectRcs, VesselPowerIndependentOfRayCount)
{
    FmcwRadarConfig few = aspectConfig({{0.0, 100.0}, {180.0, 100.0}});
    few.targetRaySpacingM = 0.4;

    FmcwRadarConfig many = few;
    many.targetRaySpacingM = 0.01;
    many.maxTargetedRaysPerAzimuth = 100000;

    const Box cube = cubeAt(400.0, 1.0, 0.0);
    const RadarFrame a = scanBoresight(few, {cube});
    const RadarFrame b = scanBoresight(many, {cube});

    EXPECT_LE(a.timing.hitCount, 20u);
    EXPECT_GE(b.timing.hitCount, 5000u);
    EXPECT_NEAR(framePower(a) / framePower(b), 1.0, 0.01);

    // Radar equation for a 100 m^2 point target at 400 m on boresight,
    // with a constant-gain antenna (the MAS10 table already drops
    // ~0.1 dB within the cube's 0.07 deg).
    FmcwRadarConfig flat = many;
    flat.antennaModel = "constant";
    flat.horizontalSampleSpanDeg = 0.9;
    const double lambda = 299792458.0 / 76.5e9;
    const double expected = flat.transmitPowerW * flat.boresightGainLinear *
                            flat.boresightGainLinear * lambda * lambda * 100.0 /
                            (std::pow(4.0 * M_PI, 3) * std::pow(400.0, 4));
    EXPECT_NEAR(framePower(scanBoresight(flat, {cube})) / expected, 1.0, 0.002);
}

TEST(AspectRcs, PowerFollowsTheTable)
{
    const FmcwRadarConfig config = aspectConfig(kShipTable);

    // yaw theta puts the bow at aspect psi = 180 - theta (deg).
    const auto power = [&config](double psiDeg) {
        const double yaw = (180.0 - psiDeg) * M_PI / 180.0;
        return framePower(scanBoresight(config, {cubeAt(400.0, 0.5, yaw)}));
    };

    const double side = power(90.0);
    EXPECT_NEAR(power(0.0) / side, 10.0 / 1000.0, 0.01 * 0.01);
    EXPECT_NEAR(power(45.0) / side, 505.0 / 1000.0, 0.01 * 0.505);
    EXPECT_NEAR(power(180.0) / side, 100.0 / 1000.0, 0.01 * 0.1);
}

TEST(AspectRcs, UnknownBowUsesTheTableMean)
{
    Box unknown = cubeAt(400.0, 0.5, 0.3);
    unknown.knownBow = false;

    const double withMean =
        framePower(scanBoresight(aspectConfig({{0.0, 527.5}, {180.0, 527.5}}), {unknown}));
    const double fromTable = framePower(scanBoresight(aspectConfig(kShipTable), {unknown}));

    EXPECT_NEAR(fromTable / withMean, 1.0, 1e-12);
}

TEST(AspectRcs, EachVesselKeepsItsOwnRcs)
{
    const FmcwRadarConfig config = aspectConfig({{0.0, 100.0}, {180.0, 100.0}});

    Box left = cubeAt(400.0, 0.5, 0.0, 1);
    Box right = left;
    left.centre.x = -0.6;
    right.centre.x = 0.6;
    right.objectId = 2;

    const double one = framePower(scanBoresight(config, {left}));
    const double two = framePower(scanBoresight(config, {left, right}));
    EXPECT_NEAR(two / one, 2.0, 0.02);

    // Same object id: one vessel, one RCS.
    right.objectId = 1;
    EXPECT_NEAR(framePower(scanBoresight(config, {left, right})) / one, 1.0, 0.01);
}

TEST(AspectRcs, PerModelTableByName)
{
    FmcwRadarConfig config = aspectConfig({{0.0, 100.0}, {180.0, 100.0}});
    const double byDefault = framePower(scanBoresight(config, {cubeAt(400.0, 0.5, 0.0)}));

    config.aspectRcs.models["ship"] = {{0.0, 1000.0}, {180.0, 1000.0}};
    const double named = framePower(scanBoresight(config, {cubeAt(400.0, 0.5, 0.0)}));

    EXPECT_NEAR(named / byDefault, 10.0, 1e-9);
}

TEST(ConfigValidation, RejectsInvalidAspectRcs)
{
    FmcwRadarConfig bad = aspectConfig({{90.0, 100.0}, {0.0, 100.0}});
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = aspectConfig({{0.0, -1.0}});
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = aspectConfig({});
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = mas10Config();
    bad.scatteringModel = "surf_and_aspect";
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);
}

}  // namespace
