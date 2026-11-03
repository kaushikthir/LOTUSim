#include <fmcw_radar/config/ConfigValidation.hpp>
#include <fmcw_radar/scattering/AspectRcsScatter.hpp>
#include <stdexcept>
#include <string>

namespace fmcw_radar {

namespace {

// Allows spans written to the precision of the beamwidth (e.g. 0.9 / 1.8).
constexpr double kSpanTolerance = 1.0e-6;

void require(bool condition, const std::string& reason)
{
    if (!condition) {
        throw std::invalid_argument("Invalid radar config: " + reason);
    }
}

}  // namespace

FmcwRadarConfig resolveAndValidate(const FmcwRadarConfig& config)
{
    FmcwRadarConfig resolved = config;
    MeasurementConfig& measurement = resolved.measurement;

    // Shorthand for the bundled coherent FMCW processing.
    if (measurement.model == "fmcw_hann_coherent") {
        measurement.model = "direct";
        measurement.phase = true;
        measurement.accumulation = "coherent";
        measurement.psf = "hann";
    }

    require(
        measurement.model == "direct",
        "unknown measurement model \"" + measurement.model +
            "\" (expected \"direct\" or \"fmcw_hann_coherent\")");

    require(
        measurement.accumulation == "sum" || measurement.accumulation == "max" ||
            measurement.accumulation == "coherent",
        "unknown accumulation \"" + measurement.accumulation +
            "\" (expected \"sum\", \"max\" or \"coherent\")");

    require(
        measurement.psf == "none" || measurement.psf == "hann" ||
            measurement.psf == "mas10_measured",
        "unknown psf \"" + measurement.psf +
            "\" (expected \"none\", \"hann\" or \"mas10_measured\")");

    require(
        measurement.psf != "mas10_measured" || measurement.accumulation != "coherent",
        "psf \"mas10_measured\" is a measured power response with no phase; "
        "use it with accumulation \"sum\", or psf \"hann\" for coherent");

    require(
        measurement.accumulation != "coherent" || measurement.phase,
        "accumulation \"coherent\" requires phase = true (EXT-COHERENT "
        "depends on EXT-PHASE)");

    require(
        measurement.accumulation != "max" || measurement.psf == "none",
        "accumulation \"max\" is only defined for direct cells; use \"sum\" "
        "or \"coherent\" with psf \"" + measurement.psf + "\"");

    if (resolved.antennaModel == "constant") {
        require(
            resolved.horizontalSampleSpanDeg <=
                    0.5 * resolved.horizontalBeamwidthDeg + kSpanTolerance &&
                resolved.verticalSampleSpanDeg <=
                    0.5 * resolved.verticalBeamwidthDeg + kSpanTolerance,
            "a constant-gain antenna gives every sampled ray full gain, so the "
            "sample spans (+-" +
                std::to_string(resolved.horizontalSampleSpanDeg) + " x +-" +
                std::to_string(resolved.verticalSampleSpanDeg) +
                " deg) must not exceed half the beamwidths (" +
                std::to_string(0.5 * resolved.horizontalBeamwidthDeg) + " x " +
                std::to_string(0.5 * resolved.verticalBeamwidthDeg) +
                " deg); use a beam-shaping antenna for a wider window");
    }

    require(
        resolved.samplingMode == "grid" || resolved.samplingMode == "targeted",
        "unknown sampling mode \"" + resolved.samplingMode +
            "\" (expected \"grid\" or \"targeted\")");

    require(
        resolved.targetRaySpacingM > 0.0,
        "target_ray_spacing_m must be positive");

    require(
        resolved.maxTargetedRaysPerAzimuth > 0,
        "max_rays_per_azimuth must be positive");

    if (resolved.scatteringModel == "surf") {
        require(
            resolved.surfDiffuse >= 0.0 && resolved.surfSpecular >= 0.0 &&
                resolved.surfExponent >= 0.0 && resolved.surfReflectance >= 0.0,
            "surf_diffuse, surf_specular, surf_exponent and surf_reflectance "
            "must not be negative");
    }

    require(
        resolved.scatteringModel == "surf" || resolved.scatteringModel == "constant_rcs" ||
            resolved.scatteringModel == "aspect_rcs",
        "unknown scattering_model \"" + resolved.scatteringModel +
            "\" (expected \"surf\", \"constant_rcs\" or \"aspect_rcs\"); "
            "surface response and aspect RCS are alternatives, never combined");

    if (resolved.scatteringModel == "aspect_rcs") {
        try {
            AspectRcsScatter::validate(resolved.aspectRcs.defaultTable, "default");
            for (const auto& [name, table] : resolved.aspectRcs.models) {
                AspectRcsScatter::validate(table, name);
            }
        } catch (const std::invalid_argument& error) {
            require(false, error.what());
        }
    }

    if (resolved.weather.enabled) {
        const WeatherConfig& w = resolved.weather;

        require(
            w.gasDbPerKm >= 0.0 && w.rainRateMmH >= 0.0 && w.rainK >= 0.0 &&
                w.rainAlpha >= 0.0 && w.fogLiquidWaterGM3 >= 0.0,
            "weather gas_db_per_km, rain_rate_mm_h, rain_k, rain_alpha and "
            "fog_liquid_water_g_m3 must not be negative");

        // P.840 water permittivity model; fog is liquid down to about -8 C.
        require(
            w.fogTemperatureC >= -40.0 && w.fogTemperatureC <= 50.0,
            "weather fog_temperature_c must be -40..50 C");
    }

    if (resolved.doppler.enabled) {
        const DopplerConfig& d = resolved.doppler;

        require(
            d.sweep == "up" || d.sweep == "down" || d.sweep == "triangle",
            "unknown doppler sweep \"" + d.sweep +
                "\" (expected \"up\", \"down\" or \"triangle\")");

        require(
            d.chirpDurationS > 0.0 && d.bandwidthHz > 0.0,
            "doppler chirp_duration_s and bandwidth_hz must be positive");
    }

    if (resolved.multipath.enabled) {
        const MultipathConfig& m = resolved.multipath;

        require(
            m.maxBounces >= 1 && m.maxBounces <= 6,
            "multipath max_bounces must be 1..6 (1 = first hit only)");

        require(
            m.objectReflectionPower >= 0.0 && m.objectReflectionPower <= 1.0,
            "multipath object_reflection_power must be 0..1");

        require(
            m.polarisation == "H" || m.polarisation == "V",
            "multipath polarisation must be \"H\" or \"V\"");

        require(
            m.seaRmsHeightM >= 0.0 && m.seaPermittivityIm >= 0.0 &&
                m.seaRadarHeightM >= 0.0,
            "multipath sea_rms_height_m, sea_permittivity_im and "
            "sea_radar_height_m must not be negative");

        // Aspect RCS already stands for the whole vessel, bounces included.
        require(
            resolved.scatteringModel != "aspect_rcs",
            "multipath works per surface; use it with \"surf\" or "
            "\"constant_rcs\", not \"aspect_rcs\" (whole-vessel RCS)");
    }

    const ClutterConfig& clutter = resolved.clutter;

    require(
        clutter.model == "none" || clutter.model == "sea_git",
        "unknown clutter model \"" + clutter.model +
            "\" (expected \"none\" or \"sea_git\")");

    if (clutter.model == "sea_git") {
        require(
            resolved.carrierFrequencyHz >= 1e9 &&
                resolved.carrierFrequencyHz <= 100e9,
            "the GIT sea clutter model is defined for 1-100 GHz");

        require(
            clutter.seaState >= 1.0 && clutter.seaState <= 6.0,
            "clutter sea_state must be 1..6 (GIT model range); use model "
            "\"none\" for a calm sea");

        require(
            clutter.polarisation == "H" || clutter.polarisation == "V",
            "clutter polarisation must be \"H\" or \"V\"");

        require(
            clutter.distribution == "k" || clutter.distribution == "rayleigh",
            "unknown clutter distribution \"" + clutter.distribution +
                "\" (expected \"k\" or \"rayleigh\")");

        require(clutter.kShape > 0.0, "clutter k_shape must be positive");

        require(clutter.textureCellM > 0.0, "clutter texture_cell_m must be positive");

        require(
            clutter.textureDriftMps >= 0.0,
            "clutter texture_drift_mps must not be negative");
    }

    return resolved;
}

}  // namespace fmcw_radar
