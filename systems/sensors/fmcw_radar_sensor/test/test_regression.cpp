/*
 * Regression check: every range bin of every azimuth, for several
 * configurations over a fixed box scene, must match the recorded
 * baseline bit for bit. The baseline was recorded before the
 * EXT-WEATHER / EXT-DOPPLER / EXT-ASPECT / EXT-MPATH work, so this
 * proves those extensions change nothing while switched off.
 *
 * Re-record (only when an output change is intended):
 *     FMCW_REGRESSION_WRITE=1 ./test_fmcw_radar_regression
 */
#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "BoxScene.hpp"
#include "fmcw_radar/config/ConfigLoader.hpp"
#include "fmcw_radar/fmcw_radar.hpp"

namespace {

using namespace fmcw_radar;
using fmcw_radar::test::Box;
using fmcw_radar::test::BoxScene;

const std::string kBaselineFile =
    std::string(FMCW_RADAR_TEST_DATA_DIR) + "/regression_baseline.txt";

std::vector<Box> harbourBoxes()
{
    return {
        // Ship near boresight, turned 0.3 rad.
        {{0.0, 1.0, -150.0}, {2.0, 1.5, 8.0}, 0.3, 1, "ship_a"},
        // Partly hidden behind ship_a.
        {{1.5, 1.0, -175.0}, {1.0, 1.0, 1.0}, 0.0, 2, "hidden"},
        {{80.0, 0.5, -300.0}, {1.5, 1.0, 5.0}, -1.0, 3, "ship_b"},
        {{-400.0, 2.0, -700.0}, {5.0, 3.0, 20.0}, 2.0, 4, "ship_far"},
        {{20.0, 0.0, -30.0}, {0.3, 0.3, 0.3}, 0.0, 5, "buoy"},
        // Astern of the radar.
        {{0.0, 0.0, 120.0}, {3.0, 2.0, 10.0}, 0.0, 6, "astern"},
        // L-shaped corner (two walls) to starboard.
        {{250.0, 1.0, -250.0}, {4.0, 2.0, 0.2}, 0.7, 7, "wall_a"},
        {{247.0, 1.0, -246.0}, {0.2, 2.0, 4.0}, 0.7, 8, "wall_b"},
    };
}

FmcwRadarConfig radarJson()
{
    return loadRadarConfig(std::string(FMCW_RADAR_SOURCE_CONFIG_DIR) + "/radar.json");
}

struct Scenario {
    std::string name;
    FmcwRadarConfig config;
    SeaGeometry sea;
    double startSeconds{0.0};
};

std::vector<Scenario> scenarios()
{
    std::vector<Scenario> list;

    list.push_back({"radar_json", radarJson(), {}, 0.0});

    {
        FmcwRadarConfig c = radarJson();
        c.samplingMode = "grid";
        list.push_back({"radar_json_grid", c, {}, 0.0});
    }

    {
        // Struct defaults = spec V0 (constant antenna, constant RCS, grid).
        FmcwRadarConfig c;
        c.carrierFrequencyHz = 76.5e9;
        list.push_back({"v0_defaults", c, {}, 0.0});

        c.measurement.accumulation = "max";
        list.push_back({"v0_max", c, {}, 0.0});
    }

    {
        FmcwRadarConfig c = radarJson();
        c.measurement.model = "fmcw_hann_coherent";
        list.push_back({"hann_coherent", c, {}, 0.0});
    }

    {
        FmcwRadarConfig c = radarJson();
        c.noise.model = "thermal";
        c.noise.parameters["power_w"] = 5.2e-19;
        c.clutter.model = "sea_git";
        SeaGeometry sea;
        sea.radarHeightM = 4.0;
        sea.worldXM = 12.0;
        sea.worldYM = -7.0;
        sea.worldYawRad = 0.4;
        list.push_back({"noise_clutter", c, sea, 12.5});
    }

    return list;
}

// FNV-1a over the exact bytes of every bin, timestamp and azimuth.
std::uint64_t hashFrame(const RadarFrame& frame)
{
    std::uint64_t hash = 1469598103934665603ULL;

    const auto mix = [&hash](const void* data, std::size_t size) {
        const auto* bytes = static_cast<const unsigned char*>(data);
        for (std::size_t i = 0; i < size; ++i) {
            hash = (hash ^ bytes[i]) * 1099511628211ULL;
        }
    };

    for (const AzimuthProfile& profile : frame.profiles) {
        mix(&profile.timestampSeconds, sizeof(double));
        mix(&profile.azimuthRad, sizeof(double));
        mix(profile.bins.data(), profile.bins.size() * sizeof(double));
    }

    return hash;
}

std::map<std::string, std::string> readBaseline()
{
    std::map<std::string, std::string> baseline;
    std::ifstream input(kBaselineFile);
    std::string line;

    while (std::getline(input, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream fields(line);
        std::string name;
        std::string hash;
        fields >> name >> hash;
        baseline[name] = hash;
    }

    return baseline;
}

TEST(Regression, AllBinsMatchTheRecordedBaseline)
{
    const BoxScene scene(harbourBoxes());
    const bool write = std::getenv("FMCW_REGRESSION_WRITE") != nullptr;

    std::ostringstream recorded;
    recorded << "# scenario fnv1a64 nonzero_bins total_power_w\n";

    const std::map<std::string, std::string> baseline =
        write ? std::map<std::string, std::string>{} : readBaseline();

    if (!write) {
        ASSERT_FALSE(baseline.empty()) << "no baseline at " << kBaselineFile;
    }

    for (const Scenario& scenario : scenarios()) {
        const FmcwRadar radar(scenario.config);
        const RadarFrame frame =
            radar.scan(scene, RadarPose{}, scenario.startSeconds, scenario.sea);

        std::size_t nonzero = 0;
        double total = 0.0;
        for (const AzimuthProfile& profile : frame.profiles) {
            for (double bin : profile.bins) {
                nonzero += bin != 0.0;
                total += bin;
            }
        }

        char hash[17];
        std::snprintf(hash, sizeof(hash), "%016llx",
                      static_cast<unsigned long long>(hashFrame(frame)));

        recorded << scenario.name << ' ' << hash << ' ' << nonzero << ' '
                 << total << '\n';

        // A scenario that saw nothing would make the check meaningless.
        EXPECT_GT(nonzero, 100u) << scenario.name;

        if (!write) {
            const auto expected = baseline.find(scenario.name);
            ASSERT_NE(expected, baseline.end()) << scenario.name;
            EXPECT_EQ(expected->second, hash) << scenario.name;
        }
    }

    if (write) {
        std::ofstream output(kBaselineFile);
        output << recorded.str();
        ASSERT_TRUE(output.good()) << kBaselineFile;
    }

    std::printf("%s", recorded.str().c_str());
}

}  // namespace
