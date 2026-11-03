/*
 * Unit tests for the fmcw_radar library (spec section 8.1).
 *
 * Radar frame: +X right, +Y up, -Z forward (azimuth 0 = boresight).
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include "fmcw_radar/antenna/ConstantAntennaPattern.hpp"
#include "fmcw_radar/antenna/TabulatedAntennaPattern.hpp"
#include "fmcw_radar/clutter/SeaClutter.hpp"
#include "fmcw_radar/config/ConfigLoader.hpp"
#include "fmcw_radar/config/ConfigValidation.hpp"
#include "fmcw_radar/factory/ModelFactory.hpp"
#include "fmcw_radar/fmcw_radar.hpp"
#include "fmcw_radar/noise/ThermalNoise.hpp"
#include "fmcw_radar/output/IntensityMapping.hpp"
#include "fmcw_radar/output/DirectRangeMeasurement.hpp"
#include "fmcw_radar/sampling/GridBeamSampler.hpp"
#include "fmcw_radar/sampling/TargetedSampler.hpp"
#include "fmcw_radar/scattering/SurfScatter.hpp"
#include "fmcw_radar/scan/ScanController.hpp"

namespace {

using namespace fmcw_radar;

constexpr double kPi = 3.14159265358979323846;

/*
 * Flat plates facing the radar, centred on boresight.
 * Each plate is {range, width, height}; the nearest hit wins.
 */
struct Plate {
    double rangeM;
    double widthM;
    double heightM;
};

class PlateScene : public IFmcwRadarScene {
public:
    explicit PlateScene(std::vector<Plate> plates) : plates_(std::move(plates)) {}

    bool traceNearest(const Ray& ray, SurfaceHit& hit) const override
    {
        if (ray.direction.z >= -1e-12) {
            return false;
        }

        bool found = false;

        for (const Plate& plate : plates_) {
            const double t = (-plate.rangeM - ray.origin.z) / ray.direction.z;

            if (t <= 0.0 || t > ray.maxRangeM || (found && t >= hit.distanceM)) {
                continue;
            }

            const double x = ray.origin.x + t * ray.direction.x;
            const double y = ray.origin.y + t * ray.direction.y;

            if (std::abs(x) > plate.widthM / 2 || std::abs(y) > plate.heightM / 2) {
                continue;
            }

            hit = {};
            hit.distanceM = t;
            hit.position = {x, y, -plate.rangeM};
            hit.normal = {0.0, 0.0, 1.0};
            found = true;
        }

        return found;
    }

private:
    std::vector<Plate> plates_;
};

FmcwRadarConfig baselineConfig()
{
    FmcwRadarConfig config;
    config.carrierFrequencyHz = 76.5e9;
    return config;
}

double totalPower(const RadarFrame& frame)
{
    double total = 0.0;

    for (const AzimuthProfile& profile : frame.profiles) {
        total += std::accumulate(profile.bins.begin(), profile.bins.end(), 0.0);
    }

    return total;
}

RadarFrame scanPlates(const FmcwRadarConfig& config, std::vector<Plate> plates)
{
    const FmcwRadar radar(config);
    const PlateScene scene(std::move(plates));
    return radar.scan(scene, RadarPose{}, 0.0);
}

double profilePower(const AzimuthProfile& profile)
{
    return std::accumulate(profile.bins.begin(), profile.bins.end(), 0.0);
}

// Power at boresight (azimuth 0) only.
double boresightPower(const FmcwRadarConfig& config, std::vector<Plate> plates)
{
    const FmcwRadar radar(config);
    const PlateScene scene(std::move(plates));
    return profilePower(radar.scanAzimuths(scene, RadarPose{}, 0.0, 0, 1).profiles.front());
}

// Total power over the azimuths within +-15 of boresight.
double nearBoresightPower(const FmcwRadarConfig& config, std::vector<Plate> plates)
{
    const FmcwRadar radar(config);
    const PlateScene scene(std::move(plates));
    const std::size_t n = config.azimuthCount;

    return totalPower(radar.scanAzimuths(scene, RadarPose{}, 0.0, 0, 16)) +
           totalPower(radar.scanAzimuths(scene, RadarPose{}, 0.0, n - 15, 15));
}

FmcwRadarConfig constantRcsConfig()
{
    FmcwRadarConfig config = baselineConfig();
    config.scatteringModel = "constant_rcs";
    return config;
}

// V0 plus the MAS10 antenna and SURF reduced to a flat reflectivity
// (A = 0, D = 1, n = 0, so eta = R_eff at every angle).
FmcwRadarConfig mas10Config()
{
    FmcwRadarConfig config = baselineConfig();
    config.antennaModel = "mas10_estimated";
    config.horizontalBeamwidthDeg = 1.9;
    config.verticalBeamwidthDeg = 15.7;
    config.horizontalSampleSpanDeg = 6.0;
    config.scatteringModel = "surf";
    config.surfDiffuse = 0.0;
    config.surfSpecular = 1.0;
    config.surfExponent = 0.0;
    config.surfReflectance = 1.0;
    return config;
}

// A plate this large fills the whole sampled beam at the ranges used here.
constexpr double kBeamFillingM = 5000.0;

// Runs one azimuth's returns through the configured measurement stage.
std::vector<double> measure(
    const FmcwRadarConfig& config,
    const std::vector<RangeContribution>& returns)
{
    const auto model = makeMeasurementModel(resolveAndValidate(config));

    AzimuthProfile profile;
    profile.bins.assign(6452, 0.0);
    model->process(profile, returns);
    return profile.bins;
}

}  // namespace

// ------------------------------------------------------------
// Baseline configuration (spec V0, Sec. 5.2)
// ------------------------------------------------------------

TEST(Baseline, DefaultsAreTheV0Model)
{
    const FmcwRadarConfig config;

    EXPECT_EQ(config.antennaModel, "constant");
    EXPECT_EQ(config.scatteringModel, "constant_rcs");
    EXPECT_EQ(config.measurement.model, "direct");
    EXPECT_EQ(config.measurement.accumulation, "sum");
    EXPECT_EQ(config.noise.model, "none");
    EXPECT_EQ(config.clutter.model, "none");
    EXPECT_DOUBLE_EQ(config.horizontalSampleSpanDeg, 0.9);
    EXPECT_DOUBLE_EQ(config.verticalSampleSpanDeg, 8.0);
}

TEST(Baseline, MatchesRadarEquationForBeamFillingTarget)
{
    /*
     * eq. 42 summed over all rays (sum w_i = 1) for a plate that fills
     * the sampled beam: P = Pt G^2 lambda^2 sigma / ((4 pi)^3 R^4).
     */
    const FmcwRadarConfig config = baselineConfig();
    const double rangeM = 150.0;

    const double lambda = 299792458.0 / config.carrierFrequencyHz;
    const double expectedW =
        config.transmitPowerW * config.boresightGainLinear *
        config.boresightGainLinear * lambda * lambda * config.constantRcsM2 /
        (std::pow(4.0 * 3.14159265358979323846, 3) * std::pow(rangeM, 4));

    const double powerW =
        boresightPower(config, {{rangeM, kBeamFillingM, kBeamFillingM}});

    // Off-boresight rays reach a flat plate at R / cos(angle), about
    // 1.3% less power on average over +-8 deg.
    EXPECT_NEAR(powerW / expectedW, 0.987, 0.01);
}

// ------------------------------------------------------------
// Scan geometry (SCAN-1)
// ------------------------------------------------------------

TEST(ScanController, AzimuthAndTimestampFormulas)
{
    const FmcwRadarConfig config = baselineConfig();
    const ScanController controller(config);
    const double t0 = 12.5;

    for (std::size_t k : {0u, 1u, 100u, 399u}) {
        const ScanStep step = controller.step(k, RadarPose{}, t0);

        EXPECT_NEAR(step.azimuthRad, 2.0 * kPi * k / config.azimuthCount, 1e-12);
        EXPECT_NEAR(
            step.timestampSeconds,
            t0 + k / (config.azimuthCount * config.rotationRateHz),
            1e-12);
    }

    // MAS10: 1.25 ms between azimuths.
    EXPECT_NEAR(
        controller.step(1, RadarPose{}, 0.0).timestampSeconds,
        1.25e-3,
        1e-12);
}

TEST(RadarFrame, OneProfilePerAzimuthWithFullBinCount)
{
    const RadarFrame frame = scanPlates(baselineConfig(), {});

    ASSERT_EQ(frame.profiles.size(), 400u);
    EXPECT_EQ(frame.profiles.front().bins.size(), 6452u);  // ceil(1000 / 0.155)
}

// ------------------------------------------------------------
// Beam sampling (SCAN-3)
// ------------------------------------------------------------

TEST(GridBeamSampler, WeightsSumToOne)
{
    for (auto [nh, nv] : {std::pair{61u, 9u}, {121u, 17u}, {1u, 1u}, {7u, 33u}}) {
        const GridBeamSampler sampler(0.1, 0.14, nh, nv);
        double sum = 0.0;

        for (const BeamSample& sample : sampler.samples()) {
            sum += sample.weight;
        }

        EXPECT_EQ(sampler.samples().size(), static_cast<std::size_t>(nh) * nv);
        EXPECT_NEAR(sum, 1.0, 1e-12) << nh << "x" << nv;
    }
}

TEST(GridBeamSampler, SolidAnglesCoverTheSamplingWindow)
{
    const double h = 6.0 * kPi / 180.0;
    const double v = 8.0 * kPi / 180.0;
    const GridBeamSampler sampler(h, v, 61, 9);

    double sum = 0.0;

    for (const BeamSample& sample : sampler.samples()) {
        sum += sample.solidAngleSr;
    }

    // Exact window: 2h * 2 sin(v).
    EXPECT_NEAR(sum, 2.0 * h * 2.0 * std::sin(v), 0.005 * sum);
}

// ------------------------------------------------------------
// Measurement formation (BIN-1..BIN-3)
// ------------------------------------------------------------

TEST(DirectRangeMeasurement, ReturnLandsInFloorBin)
{
    const FmcwRadarConfig config = baselineConfig();
    const DirectRangeMeasurement measurement(config);

    AzimuthProfile profile;
    profile.bins.assign(6452, 0.0);

    const std::size_t expectedBin = 645;
    const double rangeM = (expectedBin + 0.7) * config.rangeBinSizeM;

    measurement.process(profile, {{rangeM, 2.0e-9, 0.25}});

    for (std::size_t bin = 0; bin < profile.bins.size(); ++bin) {
        if (bin == expectedBin) {
            EXPECT_DOUBLE_EQ(profile.bins[bin], 2.0e-9 * 0.25);
        } else {
            ASSERT_EQ(profile.bins[bin], 0.0) << "unexpected power in bin " << bin;
        }
    }
}

TEST(DirectRangeMeasurement, SumAndMaxAccumulation)
{
    FmcwRadarConfig config = baselineConfig();
    const double rangeM = 10.05;  // bin 64
    const std::vector<RangeContribution> returns{
        {rangeM, 1.0, 0.5},
        {rangeM, 3.0, 0.5},
    };

    AzimuthProfile profile;
    profile.bins.assign(6452, 0.0);

    DirectRangeMeasurement(config).process(profile, returns);
    EXPECT_DOUBLE_EQ(profile.bins[64], 2.0);

    config.measurement.accumulation = "max";
    DirectRangeMeasurement(config).process(profile, returns);
    EXPECT_DOUBLE_EQ(profile.bins[64], 1.5);
}

TEST(DirectRangeMeasurement, IgnoresReturnsBeyondMaxRange)
{
    const FmcwRadarConfig config = baselineConfig();
    AzimuthProfile profile;
    profile.bins.assign(6452, 0.0);

    DirectRangeMeasurement(config).process(profile, {{1000.5, 1.0, 1.0}});

    EXPECT_EQ(std::accumulate(profile.bins.begin(), profile.bins.end(), 0.0), 0.0);
}

TEST(MeasurementConfig, RejectsUnknownModelAndAccumulation)
{
    FmcwRadarConfig config = baselineConfig();

    config.measurement.model = "bogus";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);

    config.measurement.model = "direct";
    config.measurement.accumulation = "average";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);
}

// ------------------------------------------------------------
// Shipped configuration files (CFG-1)
// ------------------------------------------------------------

// radar.json is the one active config and extensions are toggled in
// it, so only that it loads, validates and keeps the MAS10 sensor is
// checked here.
TEST(ConfigFiles, RadarJsonLoadsAndValidates)
{
    const FmcwRadarConfig config =
        loadRadarConfig(std::string(FMCW_RADAR_SOURCE_CONFIG_DIR) + "/radar.json");
    const FmcwRadar radar(config);  // must pass validation

    EXPECT_EQ(config.azimuthCount, 400u);
    EXPECT_DOUBLE_EQ(config.rangeBinSizeM, 0.155);
    EXPECT_DOUBLE_EQ(config.rotationRateHz, 2.0);
    EXPECT_EQ(config.scatteringModel, "surf");
    EXPECT_EQ(config.samplingMode, "targeted");
}

// ------------------------------------------------------------
// Extension switches and dependency rules (SRS 6.2)
// ------------------------------------------------------------

TEST(ConfigValidation, CoherentRequiresPhase)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.accumulation = "coherent";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);

    config.measurement.phase = true;
    EXPECT_NO_THROW(FmcwRadar{config});
}

TEST(ConfigValidation, MaxAccumulationOnlyWithDirectCells)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.accumulation = "max";
    config.measurement.psf = "hann";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);

    config.measurement.psf = "none";
    EXPECT_NO_THROW(FmcwRadar{config});
}

TEST(ConfigValidation, RejectsUnknownPsf)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.psf = "gaussian";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);
}

TEST(ConfigValidation, ConstantAntennaCannotSampleBeyondItsBeam)
{
    FmcwRadarConfig config = baselineConfig();
    config.horizontalSampleSpanDeg = 6.0;
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);

    // A beam-shaping antenna may use the wider window.
    EXPECT_NO_THROW(FmcwRadar{mas10Config()});
}

TEST(ConfigValidation, CoherentShorthandExpandsToThreeExtensions)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.model = "fmcw_hann_coherent";

    const FmcwRadar radar(config);
    const MeasurementConfig& resolved = radar.config().measurement;

    EXPECT_EQ(resolved.model, "direct");
    EXPECT_TRUE(resolved.phase);
    EXPECT_EQ(resolved.accumulation, "coherent");
    EXPECT_EQ(resolved.psf, "hann");
}

// ------------------------------------------------------------
// EXT-PSF (noncoherent, range only)
// ------------------------------------------------------------

TEST(NoncoherentPsf, SpreadsPowerAroundTargetAndConservesIt)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.psf = "hann";

    const double rangeM = 150.0;
    const double powerW = 4.0e-12;
    const std::vector<double> bins = measure(config, {{rangeM, powerW, 1.0}});

    const auto peak = static_cast<std::size_t>(
        std::max_element(bins.begin(), bins.end()) - bins.begin());
    const auto litBins =
        std::count_if(bins.begin(), bins.end(), [](double b) { return b > 0.0; });

    EXPECT_NEAR(std::accumulate(bins.begin(), bins.end(), 0.0) / powerW, 1.0, 0.01);
    EXPECT_GE(litBins, 3);
    EXPECT_NEAR(static_cast<double>(peak), rangeM / config.rangeBinSizeM, 1.0);
}

TEST(MeasuredPsf, MatchesTheRecordedMas10RangeResponseAndConservesPower)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.psf = "mas10_measured";

    // Exactly mid-bin, so the return's own bin is floor(R / dR).
    const std::size_t target = 1000;
    const double rangeM = (static_cast<double>(target) + 0.5) * config.rangeBinSizeM;
    const double powerW = 4.0e-12;
    const std::vector<double> bins = measure(config, {{rangeM, powerW, 1.0}});

    EXPECT_NEAR(std::accumulate(bins.begin(), bins.end(), 0.0) / powerW, 1.0, 1e-9);

    // Peak keeps -5.1 dB of the power (tools/fit_range_psf.py).
    EXPECT_NEAR(10.0 * std::log10(bins[target] / powerW), -5.11, 0.02);

    // Shape relative to the peak, symmetric: -2.0, -7.2, -20.2 dB at 1, 2, 8 bins.
    const auto relativeDb = [&](std::size_t bin) {
        return 10.0 * std::log10(bins[bin] / bins[target]);
    };
    EXPECT_NEAR(relativeDb(target + 1), -2.0, 1e-9);
    EXPECT_NEAR(relativeDb(target - 1), -2.0, 1e-9);
    EXPECT_NEAR(relativeDb(target + 2), -7.2, 1e-9);
    EXPECT_NEAR(relativeDb(target - 8), -20.2, 1e-9);

    // Ends at +-19 bins (about 3 m).
    EXPECT_GT(bins[target + 19], 0.0);
    EXPECT_EQ(bins[target + 20], 0.0);
    EXPECT_EQ(bins[target - 20], 0.0);
}

TEST(ConfigValidation, MeasuredPsfIsNoncoherentOnly)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.psf = "mas10_measured";
    EXPECT_NO_THROW(FmcwRadar{config});

    config.measurement.phase = true;
    config.measurement.accumulation = "coherent";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);

    config.measurement.accumulation = "max";
    EXPECT_THROW(FmcwRadar{config}, std::invalid_argument);
}

TEST(NoncoherentPsf, PhaseAloneDoesNotChangeTheOutput)
{
    FmcwRadarConfig withoutPhase = baselineConfig();
    withoutPhase.measurement.psf = "hann";

    FmcwRadarConfig withPhase = withoutPhase;
    withPhase.measurement.phase = true;

    const std::vector<RangeContribution> returns{
        {150.0, 1.0e-12, 1.0}, {150.001, 1.0e-12, 1.0}};

    EXPECT_EQ(measure(withoutPhase, returns), measure(withPhase, returns));
}

// ------------------------------------------------------------
// EXT-PHASE + EXT-COHERENT (direct cells)
// ------------------------------------------------------------

TEST(CoherentAccumulation, ReturnsInOneCellInterfere)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.phase = true;
    config.measurement.accumulation = "coherent";

    const double lambda = 299792458.0 / config.carrierFrequencyHz;
    const double rangeM = 150.0;  // bin 967, well away from its edges
    const std::size_t bin = 967;

    // Half a wavelength apart: round-trip phase differs by 2 pi.
    const std::vector<double> inPhase =
        measure(config, {{rangeM, 1.0, 1.0}, {rangeM + lambda / 2.0, 1.0, 1.0}});

    // A quarter wavelength apart: round-trip phase differs by pi.
    const std::vector<double> antiPhase =
        measure(config, {{rangeM, 1.0, 1.0}, {rangeM + lambda / 4.0, 1.0, 1.0}});

    EXPECT_NEAR(inPhase[bin], 4.0, 1e-6);
    EXPECT_NEAR(antiPhase[bin], 0.0, 1e-6);

    // Noncoherent sum of the same returns is always 2.
    config.measurement.accumulation = "sum";
    EXPECT_NEAR(
        measure(config, {{rangeM, 1.0, 1.0}, {rangeM + lambda / 4.0, 1.0, 1.0}})[bin],
        2.0,
        1e-12);
}

// ------------------------------------------------------------
// Return power (PWR-1, PWR-2)
// ------------------------------------------------------------

TEST(ReturnPower, ConstantRcsFollowsInverseFourthPowerForBeamFillingTarget)
{
    const FmcwRadarConfig config = constantRcsConfig();
    const std::vector<Plate> near{{100.0, kBeamFillingM, kBeamFillingM}};
    const std::vector<Plate> far{{200.0, kBeamFillingM, kBeamFillingM}};

    const double nearPower = boresightPower(config, near);
    const double farPower = boresightPower(config, far);

    ASSERT_GT(farPower, 0.0);
    EXPECT_NEAR(nearPower / farPower, 16.0, 16.0 * 0.01);
}

TEST(ReturnPower, ConstantRcsIncreasingRayCountDoesNotIncreasePower)
{
    FmcwRadarConfig coarse = constantRcsConfig();
    FmcwRadarConfig fine = constantRcsConfig();
    fine.horizontalSamples = 2 * coarse.horizontalSamples - 1;
    fine.verticalSamples = 2 * coarse.verticalSamples - 1;

    const std::vector<Plate> plate{{150.0, kBeamFillingM, kBeamFillingM}};

    const double coarsePower = boresightPower(coarse, plate);
    const double finePower = boresightPower(fine, plate);

    ASSERT_GT(coarsePower, 0.0);
    EXPECT_NEAR(finePower / coarsePower, 1.0, 0.02);
}

TEST(SurfAreaDensity, BeamFillingSurfaceFallsAsInverseSquare)
{
    const FmcwRadarConfig config = mas10Config();

    const double nearPower =
        boresightPower(config, {{100.0, kBeamFillingM, kBeamFillingM}});
    const double farPower =
        boresightPower(config, {{200.0, kBeamFillingM, kBeamFillingM}});

    ASSERT_GT(farPower, 0.0);
    EXPECT_NEAR(nearPower / farPower, 4.0, 4.0 * 0.01);
}

TEST(SurfAreaDensity, TargetSmallerThanBeamFallsAsInverseFourthPower)
{
    // Fine sampling so a 10 m plate is resolved at both ranges.
    FmcwRadarConfig config = mas10Config();
    config.horizontalSamples = 121;
    config.verticalSamples = 401;

    const double nearPower = nearBoresightPower(config, {{100.0, 10.0, 10.0}});
    const double farPower = nearBoresightPower(config, {{200.0, 10.0, 10.0}});

    ASSERT_GT(farPower, 0.0);
    // Constant-RCS rays gave ~R^-6 (ratio 64) here; R^-2 would be 4.
    EXPECT_NEAR(nearPower / farPower, 16.0, 16.0 * 0.15);
}

TEST(SurfAreaDensity, PowerIndependentOfRayCountAndSamplingWindow)
{
    const FmcwRadarConfig base = mas10Config();
    const std::vector<Plate> plate{{150.0, kBeamFillingM, kBeamFillingM}};
    const double reference = boresightPower(base, plate);

    FmcwRadarConfig denser = base;
    denser.horizontalSamples = 2 * base.horizontalSamples - 1;
    denser.verticalSamples = 2 * base.verticalSamples - 1;

    // 50% wider horizontal window, same angular spacing.
    FmcwRadarConfig wider = base;
    wider.horizontalSampleSpanDeg = 1.5 * base.horizontalSampleSpanDeg;
    wider.horizontalSamples = 91;

    ASSERT_GT(reference, 0.0);
    EXPECT_NEAR(boresightPower(denser, plate) / reference, 1.0, 0.02);
    EXPECT_NEAR(boresightPower(wider, plate) / reference, 1.0, 0.02);
}

TEST(SurfAreaDensity, PowerScalesWithReflectance)
{
    FmcwRadarConfig config = mas10Config();
    const std::vector<Plate> plate{{150.0, 20.0, 20.0}};
    const double unit = boresightPower(config, plate);

    config.surfReflectance = 0.25;

    ASSERT_GT(unit, 0.0);
    EXPECT_NEAR(boresightPower(config, plate) / unit, 0.25, 1e-9);
}

// ------------------------------------------------------------
// First-hit interaction (RAY-1)
// ------------------------------------------------------------

TEST(FirstHit, OccludedTargetProducesNoDirectReturn)
{
    const FmcwRadarConfig config = baselineConfig();

    // The near plate covers the whole sampled beam at azimuth 0
    // (+-6 deg x +-8 deg needs > 2 * 100 * tan(8 deg) = 28 m).
    const RadarFrame frame = scanPlates(
        config,
        {{100.0, 40.0, 120.0}, {200.0, kBeamFillingM, kBeamFillingM}});

    const std::vector<double>& boresight = frame.profiles.front().bins;
    const auto firstFarBin =
        static_cast<std::size_t>(std::floor(150.0 / config.rangeBinSizeM));

    double nearPower = 0.0;
    double farPower = 0.0;

    for (std::size_t bin = 0; bin < boresight.size(); ++bin) {
        (bin < firstFarBin ? nearPower : farPower) += boresight[bin];
    }

    EXPECT_GT(nearPower, 0.0);
    EXPECT_EQ(farPower, 0.0);
}

// ------------------------------------------------------------
// Optional coherent FMCW processing stays available
// ------------------------------------------------------------

TEST(FmcwHannCoherent, PeakNearTargetRange)
{
    FmcwRadarConfig config = baselineConfig();
    config.measurement.model = "fmcw_hann_coherent";

    const double rangeM = 150.0;
    const RadarFrame frame = scanPlates(config, {{rangeM, 1.0, 1.0}});

    const std::vector<double>& boresight = frame.profiles.front().bins;
    const auto peak = static_cast<std::size_t>(
        std::max_element(boresight.begin(), boresight.end()) - boresight.begin());

    ASSERT_GT(boresight[peak], 0.0);
    EXPECT_NEAR(static_cast<double>(peak), rangeM / config.rangeBinSizeM, 2.0);
}

// ------------------------------------------------------------
// Per-azimuth scanning (OUT-1, SCN-3)
// ------------------------------------------------------------

TEST(ScanAzimuths, PiecewiseScanMatchesFullScan)
{
    const FmcwRadarConfig config = baselineConfig();
    const FmcwRadar radar(config);
    const PlateScene scene({{150.0, 20.0, 20.0}});
    const double t0 = 3.0;

    const RadarFrame full = radar.scan(scene, RadarPose{}, t0);

    // Uneven chunks, as produced by stepping simulation time.
    std::size_t next = 0;

    for (std::size_t chunk : {1u, 2u, 1u, 7u, 389u}) {
        const RadarFrame part = radar.scanAzimuths(scene, RadarPose{}, t0, next, chunk);

        ASSERT_EQ(part.profiles.size(), chunk);

        for (std::size_t i = 0; i < chunk; ++i) {
            const AzimuthProfile& got = part.profiles[i];
            const AzimuthProfile& want = full.profiles[next + i];

            EXPECT_EQ(got.azimuthIndex, next + i);
            EXPECT_DOUBLE_EQ(got.timestampSeconds, want.timestampSeconds);
            EXPECT_DOUBLE_EQ(got.azimuthRad, want.azimuthRad);
            ASSERT_EQ(got.bins, want.bins) << "azimuth " << next + i;
        }

        next += chunk;
    }

    EXPECT_EQ(next, config.azimuthCount);
}

TEST(ScanAzimuths, RejectsOutOfRangeAzimuths)
{
    const FmcwRadar radar(baselineConfig());
    const PlateScene scene({});

    EXPECT_THROW(radar.scanAzimuths(scene, RadarPose{}, 0.0, 399, 2), std::out_of_range);
    EXPECT_THROW(radar.scanAzimuths(scene, RadarPose{}, 0.0, 401, 0), std::out_of_range);
}

// ------------------------------------------------------------
// MAS10 antenna pattern (EXT-ANT)
// ------------------------------------------------------------

TEST(Mas10Antenna, BeamwidthsAndSidelobesMatchFarFieldData)
{
    const auto pattern = TabulatedAntennaPattern::mas10Estimated();
    const auto deg = [](double d) { return d * kPi / 180.0; };
    const auto dB = [&](double az, double el) {
        return 10.0 * std::log10(pattern.powerGain(deg(az), deg(el)));
    };

    EXPECT_NEAR(dB(0.0, 0.0), 0.0, 1e-9);

    // 3 dB widths: 1.9 deg azimuth, 15.7 deg elevation.
    EXPECT_NEAR(dB(0.95, 0.0), -3.0, 0.05);
    EXPECT_NEAR(dB(-0.95, 0.0), -3.0, 0.05);
    EXPECT_NEAR(dB(0.0, 7.85), -3.0, 0.05);

    // Azimuth sidelobes at or below -29 dB outside the main lobe.
    for (double az = 2.2; az <= 6.0; az += 0.1) {
        EXPECT_LE(dB(az, 0.0), -29.0) << az;
    }

    // Separable: offsets in both planes add in dB.
    EXPECT_NEAR(dB(0.95, 7.85), -6.0, 0.1);
}

// ------------------------------------------------------------
// Receiver noise (EXT-NOISE, REP-1)
// ------------------------------------------------------------

TEST(ThermalNoise, MeanPowerMatchesConfiguredFloor)
{
    const ThermalNoise noise(6.4e-19, 0.0, 7);

    AzimuthProfile profile;
    profile.bins.assign(200000, 0.0);
    noise.apply(profile, {3, 1.25, 0.0, 76.5e9, 0.155});

    const double mean = profilePower(profile) / profile.bins.size();
    EXPECT_NEAR(mean / 6.4e-19, 1.0, 0.01);

    // Temperature offset scales the floor: +3 dB doubles it.
    EXPECT_NEAR(ThermalNoise(6.4e-19, 3.0, 7).meanPowerW() / 6.4e-19, 1.995, 0.01);
}

TEST(ThermalNoise, SameSeedAndAzimuthGiveIdenticalNoise)
{
    const NoiseContext context{10, 4.0, 0.0, 76.5e9, 0.155};

    AzimuthProfile a, b, c, d;
    for (AzimuthProfile* p : {&a, &b, &c, &d}) {
        p->bins.assign(1000, 0.0);
    }

    ThermalNoise(6.4e-19, 0.0, 42).apply(a, context);
    ThermalNoise(6.4e-19, 0.0, 42).apply(b, context);
    ThermalNoise(6.4e-19, 0.0, 43).apply(c, context);
    ThermalNoise(6.4e-19, 0.0, 42).apply(d, {11, 4.00125, 0.0, 76.5e9, 0.155});

    EXPECT_EQ(a.bins, b.bins);
    EXPECT_NE(a.bins, c.bins);
    EXPECT_NE(a.bins, d.bins);
}

// ------------------------------------------------------------
// Intensity mapping (OUT-3)
// ------------------------------------------------------------

TEST(IntensityMapping, DbCountsRoundTripAndClamp)
{
    const IntensityMappingConfig config;  // 0.5 dB/count from -200 dBW
    const IntensityMapping mapping(config);

    // -181.9 dBW (near the calibrated noise floor) -> count 36.
    EXPECT_EQ(mapping.toCount(6.4e-19), 36);

    EXPECT_EQ(mapping.toCount(0.0), 0);
    EXPECT_EQ(mapping.toCount(1e-30), 0);
    EXPECT_EQ(mapping.toCount(1.0), 255);

    const double p = 1e-15;
    EXPECT_NEAR(mapping.countToDb(mapping.toCount(p)), 10.0 * std::log10(p), 0.25);
}

// ------------------------------------------------------------
// Calibration against MAS10 range-target measurements
// ------------------------------------------------------------

TEST(Mas10Calibration, CornerReflectorSnrMatchesMeasurements)
{
    /*
     * 25 m^2 corner reflector, measured SNR: 100 m 61 dB, 200 m 50 dB,
     * 400 m 38.5 dB. Model it as a 2 x 2 m plate with R_eff = 25/4 so
     * sigma = 25 m^2, sampled finely enough that ray quantisation is
     * small, and compare the peak bin against the calibrated noise.
     */
    FmcwRadarConfig config = mas10Config();
    config.surfReflectance = 25.0 / 4.0;
    config.horizontalSamples = 601;
    config.verticalSamples = 321;

    const double noiseW = 5.2e-19;  // least-squares fit to all three points

    for (auto [rangeM, measuredSnrDb] :
         {std::pair{100.0, 61.0}, {200.0, 50.0}, {400.0, 38.5}}) {
        const FmcwRadar radar(config);
        const PlateScene scene({{rangeM, 2.0, 2.0}});
        const AzimuthProfile profile =
            radar.scanAzimuths(scene, RadarPose{}, 0.0, 0, 1).profiles.front();

        const double peakW = *std::max_element(profile.bins.begin(), profile.bins.end());
        const double snrDb = 10.0 * std::log10(peakW / noiseW);

        EXPECT_NEAR(snrDb, measuredSnrDb, 2.0) << "range " << rangeM << " m";
    }
}

// ------------------------------------------------------------
// Profiling (PERF-2)
// ------------------------------------------------------------

// ------------------------------------------------------------
// EXT-CLUTTER: statistical sea clutter (lit review Sec. 5.3.9)
// ------------------------------------------------------------

FmcwRadarConfig seaClutterConfig()
{
    FmcwRadarConfig config = baselineConfig();
    config.clutter.model = "sea_git";
    config.clutter.seaState = 3.0;
    config.clutter.polarisation = "H";
    return config;
}

TEST(SeaClutter, GitReflectivityMatchesReferenceValues)
{
    /*
     * Reference: GTI_SigmaSea.m (NRL/MR/5310--12-9346 Appendix A)
     * evaluated at 76.5 GHz, looking upwind.
     */
    const ConstantAntennaPattern antenna;
    FmcwRadarConfig config = seaClutterConfig();

    const SeaClutter seaState3(config, antenna);
    EXPECT_NEAR(seaState3.sigma0Db(0.5 * kPi / 180.0, 0.0), -40.7, 0.06);
    EXPECT_NEAR(seaState3.sigma0Db(2.0 * kPi / 180.0, 0.0), -36.8, 0.06);
    EXPECT_NEAR(seaState3.sigma0Db(5.0 * kPi / 180.0, 0.0), -35.6, 0.06);

    config.clutter.seaState = 6.0;
    const SeaClutter seaState6(config, antenna);
    EXPECT_NEAR(seaState6.sigma0Db(2.0 * kPi / 180.0, 0.0), -32.2, 0.06);

    config.clutter.seaState = 3.0;
    config.clutter.polarisation = "V";
    const SeaClutter vertical(config, antenna);
    EXPECT_NEAR(vertical.sigma0Db(2.0 * kPi / 180.0, 0.0), -40.8, 0.06);
}

TEST(SeaClutter, MeanPowerFollowsRadarEquationForTheLitPatch)
{
    const ConstantAntennaPattern antenna;
    const FmcwRadarConfig config = seaClutterConfig();
    const SeaClutter clutter(config, antenna);

    const double rangeM = 100.0;
    const double heightM = 2.0;
    const double grazing = std::asin(heightM / rangeM);
    const double lambda = 299792458.0 / config.carrierFrequencyHz;
    const double area = rangeM * (1.8 * kPi / 180.0) * config.rangeBinSizeM /
                        std::cos(grazing);
    const double sigma0 = std::pow(10.0, clutter.sigma0Db(grazing, 0.0) / 10.0);
    const double expected = config.transmitPowerW * config.boresightGainLinear *
                            config.boresightGainLinear * lambda * lambda * sigma0 *
                            area / (std::pow(4.0 * kPi, 3.0) * std::pow(rangeM, 4.0));

    EXPECT_NEAR(clutter.meanPowerW(rangeM, heightM, 0.0) / expected, 1.0, 1e-9);
    EXPECT_NEAR(10.0 * std::log10(expected), -176.0, 0.1);

    // No sea return without height, inside the radar height, or below the
    // +-8 deg beam (asin(2 / 14) = 8.2 deg).
    EXPECT_EQ(clutter.meanPowerW(rangeM, 0.0, 0.0), 0.0);
    EXPECT_EQ(clutter.meanPowerW(1.5, heightM, 0.0), 0.0);
    EXPECT_EQ(clutter.meanPowerW(14.0, heightM, 0.0), 0.0);
    EXPECT_GT(clutter.meanPowerW(15.0, heightM, 0.0), 0.0);
}

TEST(SeaClutter, OffOrAtSeaLevelLeavesTheV0OutputUnchanged)
{
    const std::vector<Plate> plates{{100.0, 50.0, 50.0}};
    const PlateScene scene(plates);

    const FmcwRadar v0(baselineConfig());
    const FmcwRadar withClutter(seaClutterConfig());

    const AzimuthProfile reference =
        v0.scanAzimuths(scene, RadarPose{}, 0.0, 0, 1).profiles.front();

    // Default sea geometry: height 0, so no sea return.
    const AzimuthProfile atSeaLevel =
        withClutter.scanAzimuths(scene, RadarPose{}, 0.0, 0, 1).profiles.front();
    EXPECT_EQ(atSeaLevel.bins, reference.bins);

    SeaGeometry sea;
    sea.radarHeightM = 2.0;
    const AzimuthProfile raised =
        withClutter.scanAzimuths(scene, RadarPose{}, 0.0, 0, 1, sea).profiles.front();

    // Clutter only adds power on top of the target (I <- I + C).
    double added = 0.0;

    for (std::size_t bin = 0; bin < reference.bins.size(); ++bin) {
        EXPECT_GE(raised.bins[bin], reference.bins[bin]);
        added += raised.bins[bin] - reference.bins[bin];
    }

    EXPECT_GT(added, 0.0);
}

// Samples of one range bin from independent sea patches.
std::vector<double> clutterSamples(const FmcwRadarConfig& config, std::size_t count)
{
    const ConstantAntennaPattern antenna;
    const SeaClutter clutter(config, antenna);

    const std::size_t bin = static_cast<std::size_t>(100.0 / config.rangeBinSizeM);
    const std::size_t binCount =
        static_cast<std::size_t>(config.maxRangeM / config.rangeBinSizeM);

    std::vector<double> samples;
    samples.reserve(count);

    for (std::size_t i = 0; i < count; ++i) {
        ClutterContext context;
        context.azimuthIndex = i % config.azimuthCount;
        context.timestampSeconds = 0.5 * static_cast<double>(i);
        // Bow (yaw 0) faces east: azimuth 0 looks east, crosswind for a
        // wind from the north.
        context.azimuthRad = 0.0;
        context.sea.radarHeightM = 2.0;
        // Patches 37 m apart: independent texture (cell 10 m).
        context.sea.worldYM = 37.0 * static_cast<double>(i);

        AzimuthProfile profile;
        profile.bins.assign(binCount, 0.0);
        clutter.apply(profile, context);
        samples.push_back(profile.bins[bin]);
    }

    return samples;
}

TEST(SeaClutter, KAndRayleighStatisticsHaveTheConfiguredMeanAndSpikiness)
{
    FmcwRadarConfig config = seaClutterConfig();
    config.maxRangeM = 120.0;
    config.clutter.textureDriftMps = 0.0;

    const ConstantAntennaPattern antenna;
    const double binCentreM =
        (std::floor(100.0 / config.rangeBinSizeM) + 0.5) * config.rangeBinSizeM;
    const double meanW = SeaClutter(config, antenna)
                             .meanPowerW(binCentreM, 2.0, 0.5 * kPi);

    const auto moments = [](const std::vector<double>& samples) {
        double sum = 0.0;
        double sumSquares = 0.0;

        for (double value : samples) {
            sum += value;
            sumSquares += value * value;
        }

        const double mean = sum / static_cast<double>(samples.size());
        const double meanSquare = sumSquares / static_cast<double>(samples.size());
        return std::pair<double, double>{mean, meanSquare / (mean * mean)};
    };

    // Rayleigh: E[P^2] / E[P]^2 = 2.
    config.clutter.distribution = "rayleigh";
    const auto [rayleighMean, rayleighRatio] = moments(clutterSamples(config, 20000));
    EXPECT_NEAR(rayleighMean / meanW, 1.0, 0.05);
    EXPECT_NEAR(rayleighRatio, 2.0, 0.15);

    // K with nu = 0.5: E[P^2] / E[P]^2 = 2 (1 + 1 / nu) = 6, i.e. spiky.
    config.clutter.distribution = "k";
    config.clutter.kShape = 0.5;
    const auto [kMean, kRatio] = moments(clutterSamples(config, 20000));
    EXPECT_NEAR(kMean / meanW, 1.0, 0.1);
    EXPECT_GT(kRatio, 4.0);
    EXPECT_LT(kRatio, 8.0);
}

TEST(SeaClutter, SameSeedTimeAndPlaceGiveIdenticalClutter)
{
    FmcwRadarConfig config = seaClutterConfig();
    config.maxRangeM = 300.0;

    const ConstantAntennaPattern antenna;
    const SeaClutter clutter(config, antenna);
    const std::size_t binCount =
        static_cast<std::size_t>(config.maxRangeM / config.rangeBinSizeM);

    const auto run = [&](double timestampSeconds) {
        ClutterContext context;
        context.azimuthIndex = 7;
        context.timestampSeconds = timestampSeconds;
        context.sea.radarHeightM = 2.0;

        AzimuthProfile profile;
        profile.bins.assign(binCount, 0.0);
        clutter.apply(profile, context);
        return profile.bins;
    };

    EXPECT_EQ(run(1.25), run(1.25));
    EXPECT_NE(run(1.25), run(1.75));
}

TEST(ConfigValidation, RejectsInvalidSeaClutter)
{
    FmcwRadarConfig config = seaClutterConfig();
    EXPECT_NO_THROW(FmcwRadar{config});

    FmcwRadarConfig bad = config;
    bad.clutter.model = "sea";
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.clutter.seaState = 0.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.clutter.seaState = 7.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.clutter.polarisation = "C";
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.clutter.distribution = "weibull";
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.clutter.kShape = 0.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);
}

TEST(ScanTiming, StagesAreReported)
{
    const RadarFrame frame =
        scanPlates(baselineConfig(), {{150.0, 20.0, 20.0}});

    const ScanTiming& timing = frame.timing;

    EXPECT_EQ(timing.rayCount, 400u * 61u * 9u);
    EXPECT_GT(timing.hitCount, 0u);
    EXPECT_GT(timing.totalMs, 0.0);
    EXPECT_GE(
        timing.totalMs + 1e-6,
        timing.rayGenerationMs + timing.intersectionMs + timing.returnPowerMs +
            timing.measurementMs + timing.noiseMs);
}


// ------------------------------------------------------------
// EXT-SURF (lit review Sec. 5.3.1, eq. 47-48)
// ------------------------------------------------------------

namespace {

// Plates that also report their bounding spheres, for targeted rays.
class BoundedPlateScene : public PlateScene {
public:
    explicit BoundedPlateScene(std::vector<Plate> plates)
        : PlateScene(plates), plates_(std::move(plates))
    {
    }

    std::vector<TargetBound> targetBounds() const override
    {
        std::vector<TargetBound> bounds;
        for (const Plate& plate : plates_) {
            bounds.push_back(
                {{0.0, 0.0, -plate.rangeM}, 0.5 * std::hypot(plate.widthM, plate.heightM)});
        }
        return bounds;
    }

private:
    std::vector<Plate> plates_;
};

FmcwRadarConfig surfConfig()
{
    FmcwRadarConfig config = baselineConfig();
    config.antennaModel = "mas10_estimated";
    config.horizontalSampleSpanDeg = 2.7;
    config.horizontalSamples = 55;
    config.verticalSamples = 81;
    config.scatteringModel = "surf";
    return config;
}

RadarFrame scanBounded(const FmcwRadarConfig& config, std::vector<Plate> plates,
                       std::size_t first, std::size_t count)
{
    const FmcwRadar radar(config);
    const BoundedPlateScene scene(std::move(plates));
    return radar.scanAzimuths(scene, RadarPose{}, 0.0, first, count);
}

// Power over the azimuths within +-15 of boresight.
double nearBoresightBounded(const FmcwRadarConfig& config, std::vector<Plate> plates)
{
    const std::size_t n = config.azimuthCount;
    return totalPower(scanBounded(config, plates, 0, 16)) +
           totalPower(scanBounded(config, plates, n - 15, 15));
}

}  // namespace

TEST(Surf, ReflectivityFollowsDiffusePlusSpecularLobe)
{
    const SurfScatter surf(0.05, 1.0, 32.0, 2.0);

    SurfaceHit hit;
    hit.normal = {0.0, 0.0, 1.0};
    const double range = 100.0;
    const double solidAngle = 1e-6;

    const auto rcs = [&](double alphaRad) {
        return surf.radarCrossSectionM2(
            {hit, {std::sin(alphaRad), 0.0, -std::cos(alphaRad)}, {}, 76.5e9, range, solidAngle});
    };

    const double patch = range * range * solidAngle;
    EXPECT_NEAR(rcs(0.0), 2.0 * (0.05 + 1.0) * patch, 1e-12);
    EXPECT_NEAR(rcs(kPi / 3), 2.0 * (0.05 + std::pow(0.5, 32.0)) * patch, 1e-12);
    EXPECT_TRUE(surf.isAreaDensity());
    EXPECT_THROW(SurfScatter(-1.0, 1.0, 32.0, 1.0), std::invalid_argument);
}

TEST(Surf, TargetSmallerThanBeamFallsAsInverseFourthPower)
{
    FmcwRadarConfig config = surfConfig();
    config.samplingMode = "targeted";

    const double nearPower = nearBoresightBounded(config, {{100.0, 6.0, 6.0}});
    const double farPower = nearBoresightBounded(config, {{200.0, 6.0, 6.0}});

    ASSERT_GT(farPower, 0.0);
    // R^-4: 12 dB per doubling. V0's constant RCS gives ~R^-6 here.
    EXPECT_NEAR(nearPower / farPower, 16.0, 16.0 * 0.1);
}

// ------------------------------------------------------------
// Targeted ray sampling
// ------------------------------------------------------------

TEST(TargetedSampling, MatchesADenseGridWithFarFewerRays)
{
    FmcwRadarConfig dense = surfConfig();
    dense.horizontalSamples = 271;
    dense.verticalSamples = 801;

    FmcwRadarConfig targeted = surfConfig();
    targeted.samplingMode = "targeted";

    const std::vector<Plate> plate{{300.0, 8.0, 4.0}};
    const RadarFrame denseFrame = scanBounded(dense, plate, 0, 1);
    const RadarFrame targetedFrame = scanBounded(targeted, plate, 0, 1);

    ASSERT_GT(totalPower(denseFrame), 0.0);
    EXPECT_NEAR(totalPower(targetedFrame) / totalPower(denseFrame), 1.0, 0.05);
    EXPECT_LT(targetedFrame.timing.rayCount * 20, denseFrame.timing.rayCount);
}

TEST(TargetedSampling, WithoutTargetBoundsUsesTheGrid)
{
    FmcwRadarConfig grid = surfConfig();
    FmcwRadarConfig targeted = grid;
    targeted.samplingMode = "targeted";

    // PlateScene reports no bounds.
    const RadarFrame a = scanPlates(grid, {{150.0, 20.0, 20.0}});
    const RadarFrame b = scanPlates(targeted, {{150.0, 20.0, 20.0}});

    EXPECT_EQ(a.timing.rayCount, b.timing.rayCount);
    EXPECT_DOUBLE_EQ(totalPower(a), totalPower(b));
}

TEST(TargetedSampling, RaysStayOnTheTargetAndRespectTheBudget)
{
    SamplingWindow window;
    window.halfAzimuthRad = 2.7 * kPi / 180.0;
    window.halfElevationRad = 8.0 * kPi / 180.0;
    window.gridAzimuthStepRad = 2.0 * window.halfAzimuthRad / 55.0;
    window.gridElevationStepRad = 2.0 * window.halfElevationRad / 81.0;
    window.solidAngleSr = 4.0 * window.halfAzimuthRad * window.halfElevationRad;

    // A 10 m sphere 200 m dead ahead: about +-2.9 deg, so clipped in azimuth.
    const std::vector<TargetBound> bounds{{{0.0, 0.0, -200.0}, 10.0}};

    const std::vector<BeamSample> free = targetedSamples(bounds, 0.0, 0.0, window, 0.1, 1000000);
    const std::vector<BeamSample> capped = targetedSamples(bounds, 0.0, 0.0, window, 0.1, 500);

    const auto solidAngle = [](const std::vector<BeamSample>& samples) {
        double total = 0.0;
        for (const BeamSample& s : samples) {
            total += s.solidAngleSr;
        }
        return total;
    };

    ASSERT_FALSE(free.empty());
    const double angularRadius = std::asin(10.0 / 200.0);
    for (const BeamSample& s : free) {
        EXPECT_LE(std::abs(s.azimuthOffsetRad), window.halfAzimuthRad + 1e-12);
        EXPECT_LE(std::abs(s.elevationOffsetRad), angularRadius + 1e-12);
    }

    // 0.1 m spacing on a 20 m sphere would be ~40,000 rays; the cap holds.
    EXPECT_GT(free.size(), 20000u);
    EXPECT_LE(capped.size(), 500u);
    // Same patch of sky covered either way.
    EXPECT_NEAR(solidAngle(capped) / solidAngle(free), 1.0, 1e-4);
}

TEST(ConfigValidation, RejectsInvalidTargetedSamplingAndSurf)
{
    const FmcwRadarConfig config = surfConfig();

    FmcwRadarConfig bad = config;
    bad.samplingMode = "random";
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.targetRaySpacingM = 0.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.maxTargetedRaysPerAzimuth = 0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);

    bad = config;
    bad.surfExponent = -1.0;
    EXPECT_THROW(FmcwRadar{bad}, std::invalid_argument);
}
