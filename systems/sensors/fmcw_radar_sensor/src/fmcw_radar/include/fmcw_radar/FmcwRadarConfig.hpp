#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fmcw_radar {

struct NoiseConfig {
    /*
     *     "none"     ideal, no noise
     *     "thermal"  exponential per-bin noise power; parameters:
     *                  power_w                mean per bin [W]
     *                  temperature_offset_db  e.g. +-2 for the 4 dB
     *                                         spread over -20..55 C
     */
    std::string model{"none"};

    /*
     * Allows stochastic models to be
     * repeatable when required.
     */
    std::uint64_t seed{0};

    /*
     * Parameters specific to whichever
     * noise model is selected.
     */
    std::unordered_map<std::string, double> parameters;
};

struct ClutterConfig {
    /*
     * EXT-CLUTTER (lit review Sec. 5.3.9): statistical sea clutter added
     * to every range bin after measurement, I <- I + C_sea. No sea
     * surface is ray traced.
     *
     *     "none"     no sea return (V0, spec SCN-5)
     *     "sea_git"  mean reflectivity from the GIT model, compound-K
     *                (or Rayleigh) fluctuation; see clutter/SeaClutter.hpp
     */
    std::string model{"none"};

    // Douglas sea state, 1..6 (GIT model range).
    double seaState{3.0};

    // "H" or "V". The MAS10 polarisation is not stated in the datasheet.
    std::string polarisation{"H"};

    // Compass bearing the wind blows FROM [deg]; waves run the other way.
    double windFromDeg{0.0};

    /*
     *     "k"         compound K: speckle x gamma-distributed texture
     *     "rayleigh"  speckle only (exponential power)
     */
    std::string distribution{"k"};

    // K shape nu: smaller = spikier; nu -> infinity tends to Rayleigh.
    double kShape{0.5};

    // Texture correlation length on the sea surface [m].
    double textureCellM{10.0};

    // Speed the texture drifts downwind [m/s] (wave phase speed).
    double textureDriftMps{3.0};

    // Calibration offset on the GIT reflectivity [dB].
    double sigma0OffsetDb{0.0};

    // World z of the mean sea surface [m]; radar height = sensor z - this.
    double seaSurfaceZM{0.0};

    std::uint64_t seed{2};
};

struct WeatherConfig {
    /*
     * EXT-WEATHER (lit review Sec. 5.3, Table 5): attenuation along
     * each path, one way
     *
     *     F(R) = 1 / (4 pi R^2) * 10^(-alpha R_km / 10)
     *
     * (Thieling et al. 2021, eq. 9), alpha = gas + rain + fog [dB/km].
     * Off: free space only.
     */
    bool enabled{false};

    // Oxygen + water vapour [dB/km], ITU-R P.676 at 76.5 GHz, 1013 hPa,
    // 15 C: 0.35 at 7.5 g/m^3 vapour, 0.96 at 20 g/m^3 (humid tropics).
    double gasDbPerKm{0.35};

    // Rain, ITU-R P.838-3: gamma = k R^alpha [dB/km], R in mm/h.
    // At 76.5 GHz: H k 1.1253 alpha 0.7188; V k 1.1208 alpha 0.7082.
    double rainRateMmH{0.0};
    double rainK{1.1253};
    double rainAlpha{0.7188};

    // Fog / cloud, ITU-R P.840: gamma = K_l(f, T) M [dB/km],
    // M = liquid water [g/m^3] (~0.05 moderate fog, ~0.5 thick fog).
    double fogLiquidWaterGM3{0.0};
    double fogTemperatureC{15.0};
};

struct AspectRcsConfig {
    /*
     * EXT-ASPECT (lit review Sec. 5.3, eqs. 5.17-5.18; Li et al. 2025):
     * one RCS per vessel from a table sigma(psi). psi is the horizontal
     * angle between the vessel's bow and the direction from the vessel
     * to the radar, 0 (bow-on) .. 180 deg (stern-on), linear
     * interpolation between table rows, clamped at the ends.
     */
    using Table = std::vector<std::pair<double, double>>;  // {deg, m^2}

    // Used for any model not listed in `models`. PLACEHOLDER, not
    // calibrated: a flat 100 m^2.
    Table defaultTable{{0.0, 100.0}, {180.0, 100.0}};

    // Per model: matched to the Gazebo model (instance) name first, then
    // to the asset name the adapter reads from the visual mesh path.
    std::map<std::string, Table> models;
};

struct DopplerConfig {
    /*
     * EXT-DOPPLER: a moving target's Doppler shift adds to the FMCW beat
     * frequency, so it appears shifted in range
     *
     *     v_r = velocity . ray direction   (> 0 moving away)
     *     f_D = -2 f_c v_r / c             (Richards 2014)
     *     S   = B / T_chirp
     *     dR  = -c f_D / (2 S) = f_c v_r / S   (up-chirp)
     *
     * Only the range bin moves; power uses the true range.
     */
    bool enabled{false};

    /*
     *     "up"        dR = +f_c v_r / S (receding targets look farther)
     *     "down"      dR = -f_c v_r / S
     *     "triangle"  up and down sweeps average out: dR = 0
     */
    std::string sweep{"up"};

    // MAS10 chirp unknown. 1.25 ms = upper bound from 400 azimuths in
    // 0.5 s with one chirp each (lit review); an assumption.
    double chirpDurationS{1.25e-3};

    // B = c / (2 dR) for the 0.155 m bins, assuming bin = resolution.
    double bandwidthHz{967072445.1612903};
};

struct MultipathConfig {
    /*
     * EXT-MPATH (lit review eqs. 5.19-5.21, adapted by the user: bounces
     * are mirrors, not the SOARS N-scatterer formula). Each hit spawns a
     * mirror ray; the last scatterer returns to the radar directly
     * (shadow ray checked) and, with sea_mirror, via the sea. Power
     *
     *     Pt G g_out F(L_T) sigma(L_T) F(R_R) Ae g_back Gamma w
     *
     * L_T outgoing length, R_R return length, Gamma the product of the
     * power reflection coefficients, binned at (L_T + R_R) / 2.
     */
    bool enabled{false};

    // Surfaces met by one path, the first hit included; 1 = first hit only.
    int maxBounces{2};

    // Power kept at each object mirror bounce. ASSUMPTION.
    double objectReflectionPower{0.8};

    /*
     * Flat sea plane radar_height below the radar (valid only while the
     * radar is level). Rays that reach the sea before an object reflect
     * there instead of returning directly.
     */
    bool seaMirror{false};

    // Used when the scene gives no radar height (SeaGeometry) [m].
    double seaRadarHeightM{0.0};

    // Sea water eps = re - j im, ITU-R P.527-6 at 76.5 GHz, 20 C, 35 ppt.
    double seaPermittivityRe{9.50};
    double seaPermittivityIm{18.39};

    // RMS wave height for the Ament roughness factor [m].
    double seaRmsHeightM{0.1};

    // "H" or "V" (MAS10 polarisation unknown).
    std::string polarisation{"H"};
};

struct WaveformConfig {
    /*
     * Linear FMCW waveform and range-processing configuration.
     */
    std::string model{"linear_fmcw"};

    double bandwidthHz{967072445.1612903};
    double chirpDurationS{1.0e-4};

    std::size_t adcSampleCount{8192};
    std::size_t fftSize{8192};

    std::string window{"hann_periodic"};

    /*
     * Numerical truncation controls.
     *
     * These do not define the PSF shape. The PSF coefficients
     * are calculated from the Hann-window Fourier response.
     */
    double responseFloorDb{-60.0};
    std::size_t maximumResponseHalfWidthBins{32};
};

struct MeasurementConfig {
    /*
     * How weighted ray returns become range-bin intensities. Each
     * lit-review extension that acts here has its own switch
     * (Table 5); invalid combinations are rejected at startup
     * (see config/ConfigValidation.hpp).
     *
     * model
     *     "direct"              b = floor(R / dR) cell formation (V0).
     *     "fmcw_hann_coherent"  shorthand for phase = true,
     *                           accumulation = "coherent", psf = "hann".
     */
    std::string model{"direct"};

    /*
     * EXT-PHASE: each return carries the round-trip carrier phase,
     * z = sqrt(P) exp(j phi), phi = -4 pi R / lambda. On its own it
     * does not change the output; it is needed by "coherent".
     */
    bool phase{false};

    /*
     * Accumulation of the returns in one cell:
     *
     *     "sum"       I = sum of weighted powers (V0, noncoherent)
     *     "max"       I = largest weighted power (RadaRays-style;
     *                 direct cells only, no PSF)
     *     "coherent"  I = |sum z|^2 (EXT-COHERENT, requires phase)
     */
    std::string accumulation{"sum"};

    /*
     * EXT-PSF, applied in range only while beam sampling is on
     * (lit review Sec. 5.3.8):
     *
     *     "none"  each return lands in one bin (V0)
     *     "hann"  analytic Hann-window FFT response (uses WaveformConfig);
     *             noncoherent I = x * X with x = |H|^2, or coherent
     *             I = |h * Z|^2 when accumulation = "coherent"
     *     "mas10_measured"  range response measured from MAS10 recordings
     *             (signal/MeasuredRangePsf.hpp); a power response, so
     *             noncoherent only
     */
    std::string psf{"none"};
};

/*
 * Linear power -> dB -> 8-bit counts, as the MAS10 reports intensity
 * (spec OUT-3). count = round((10 log10(P [W]) - db_offset) / db_per_count),
 * clamped to [0, 255], i.e. -200 to -72.5 dBW by default. The floor
 * keeps single-ray returns from small targets near 1 km (about
 * -192 dBW) and sits 17 dB below the calibrated noise floor
 * (5.2e-19 W = -182.8 dBW, count ~34).
 */
struct IntensityMappingConfig {
    double dbPerCount{0.5};
    double dbOffset{-200.0};
};

struct FmcwRadarConfig {
    std::string name;

    // ========================================================
    // SENSOR
    // ========================================================

    double carrierFrequencyHz{77e9};

    double maxRangeM{1000.0};

    double rangeBinSizeM{0.155};

    std::size_t azimuthCount{400};

    double rotationRateHz{2.0};

    // ========================================================
    // FMCW WAVEFORM AND RANGE PROCESSING
    // ========================================================

    WaveformConfig waveform;

    // ========================================================
    // MEASUREMENT FORMATION
    // ========================================================

    MeasurementConfig measurement;

    // ========================================================
    // ANTENNA
    // ========================================================

    /*
     * "constant"         constant gain G inside the sampled beam (spec V0)
     * "mas10_estimated"  tabulated MAS10 pattern from CST cuts (EXT-ANT)
     */
    std::string antennaModel{"constant"};

    // MAS10 datasheet: 1.8 deg horizontal, +-8 deg (16 deg) vertical.
    double horizontalBeamwidthDeg{1.8};

    double verticalBeamwidthDeg{16.0};

    // 30.2 dBi (MAS10 far-field data).
    double boresightGainLinear{1047.0};

    // ========================================================
    // TRANSMITTER
    // ========================================================

    // EIRP 26 dBm = 0.398 W  ->  Pt = EIRP / G = 3.8e-4 W.
    double transmitPowerW{3.8e-4};

    // ========================================================
    // TARGET SCATTERING
    // ========================================================

    /*
     * "surf"           EXT-SURF (lit review Sec. 5.3.1, eq. 47-48):
     *                  sigma_i = R_eff [A + D cos^n(alpha)] R^2 dOmega_i,
     *                  i.e. reflectivity per unit area, strongest where
     *                  the surface faces the radar
     * "constant_rcs"   every ray carries w_i * constant_rcs_m2 (spec V0)
     * "aspect_rcs"     EXT-ASPECT: one sigma(psi) per vessel (aspectRcs),
     *                  shared over the vessel's rays; an alternative to
     *                  "surf", never combined with it
     */
    std::string scatteringModel{"constant_rcs"};

    double constantRcsM2{10.0};

    AspectRcsConfig aspectRcs;

    // ========================================================
    // PROPAGATION
    // ========================================================

    WeatherConfig weather;

    DopplerConfig doppler;

    MultipathConfig multipath;

    // EXT-SURF parameters: diffuse A, specular D, exponent n, R_eff.
    double surfDiffuse{0.05};
    double surfSpecular{1.0};
    double surfExponent{32.0};
    double surfReflectance{1.0};

    // ========================================================
    // NUMERICAL ANTENNA SAMPLING
    // ========================================================

    std::size_t horizontalSamples{61};

    std::size_t verticalSamples{9};

    /*
     * Half-spans of the ray grid. V0 samples the full beam only:
     * +-0.9 deg (1.8 deg) x +-8 deg. A wider window is only meaningful
     * with a beam-shaping antenna model (e.g. +-6 deg for mas10_estimated).
     */
    double horizontalSampleSpanDeg{0.9};

    double verticalSampleSpanDeg{8.0};

    /*
     * "grid"      the fixed ray grid above, the same for every azimuth
     * "targeted"  rays only over each target's angular extent (from the
     *             scene's bounding spheres) inside the same window, at
     *             target_ray_spacing_m on the target, so near and far
     *             targets are sampled equally well. Falls back to the
     *             grid when the scene gives no bounds.
     */
    std::string samplingMode{"grid"};

    double targetRaySpacingM{0.1};

    // Targeted rays per azimuth at most; above it the spacing widens.
    std::size_t maxTargetedRaysPerAzimuth{10000};

    // ========================================================
    // NOISE
    //
    // Current baseline:
    //     model = "none"
    // ========================================================

    NoiseConfig noise;

    // ========================================================
    // SEA CLUTTER
    //
    // Current baseline:
    //     model = "none"
    // ========================================================

    ClutterConfig clutter;

    // ========================================================
    // OUTPUT INTENSITY MAPPING
    // ========================================================

    IntensityMappingConfig intensityMapping;
};

}  // namespace fmcw_radar
