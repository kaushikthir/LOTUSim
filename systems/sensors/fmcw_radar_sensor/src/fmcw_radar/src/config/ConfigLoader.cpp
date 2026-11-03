#include <cstdint>
#include <fmcw_radar/config/ConfigLoader.hpp>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace fmcw_radar {

FmcwRadarConfig loadRadarConfig(const std::string& filename)
{
    std::ifstream input(filename);

    if (!input) {
        throw std::runtime_error("Could not open radar config: " + filename);
    }

    // Comments (// and /* */) are allowed so the config can document itself.
    const nlohmann::json j = nlohmann::json::parse(
        input,
        /*callback=*/nullptr,
        /*allow_exceptions=*/true,
        /*ignore_comments=*/true);

    FmcwRadarConfig config;

    config.name = j.at("name").get<std::string>();

    // ========================================================
    // SENSOR
    // ========================================================

    const auto& sensor = j.at("sensor");

    config.carrierFrequencyHz = sensor.at("carrier_frequency_hz").get<double>();

    config.maxRangeM = sensor.at("max_range_m").get<double>();

    config.rangeBinSizeM = sensor.at("range_bin_size_m").get<double>();

    config.azimuthCount = sensor.at("azimuth_count").get<std::size_t>();

    config.rotationRateHz = sensor.at("rotation_rate_hz").get<double>();

    // ========================================================
    // FMCW WAVEFORM AND RANGE PROCESSING
    // ========================================================

    if (j.contains("waveform")) {
        const auto& waveform = j.at("waveform");

        config.waveform.model = waveform.value("model", config.waveform.model);

        config.waveform.bandwidthHz =
            waveform.value("bandwidth_hz", config.waveform.bandwidthHz);

        config.waveform.chirpDurationS =
            waveform.value("chirp_duration_s", config.waveform.chirpDurationS);

        config.waveform.adcSampleCount =
            waveform.value("adc_sample_count", config.waveform.adcSampleCount);

        config.waveform.fftSize =
            waveform.value("fft_size", config.waveform.fftSize);

        config.waveform.window =
            waveform.value("window", config.waveform.window);

        config.waveform.responseFloorDb = waveform.value(
            "response_floor_db",
            config.waveform.responseFloorDb);

        config.waveform.maximumResponseHalfWidthBins = waveform.value(
            "maximum_response_half_width_bins",
            config.waveform.maximumResponseHalfWidthBins);
    }

    // ========================================================
    // MEASUREMENT FORMATION
    // ========================================================

    if (j.contains("measurement")) {
        const auto& measurement = j.at("measurement");

        config.measurement.model =
            measurement.value("model", config.measurement.model);

        config.measurement.accumulation =
            measurement.value("accumulation", config.measurement.accumulation);

        config.measurement.phase =
            measurement.value("phase", config.measurement.phase);

        config.measurement.psf = measurement.value("psf", config.measurement.psf);
    }

    // ========================================================
    // ANTENNA
    // ========================================================

    const auto& antenna = j.at("antenna");

    config.antennaModel = antenna.at("model").get<std::string>();

    config.horizontalBeamwidthDeg =
        antenna.at("horizontal_beamwidth_deg").get<double>();

    config.verticalBeamwidthDeg =
        antenna.at("vertical_beamwidth_deg").get<double>();

    // ========================================================
    // SIMULATION ASSUMPTIONS
    // ========================================================

    const auto& assumptions = j.at("simulation_assumptions");

    config.transmitPowerW = assumptions.at("transmit_power_w").get<double>();

    config.boresightGainLinear =
        assumptions.at("boresight_gain_linear").get<double>();

    config.scatteringModel =
        assumptions.at("scattering_model").get<std::string>();

    config.constantRcsM2 =
        assumptions.value("constant_rcs_m2", config.constantRcsM2);

    config.surfDiffuse = assumptions.value("surf_diffuse", config.surfDiffuse);
    config.surfSpecular = assumptions.value("surf_specular", config.surfSpecular);
    config.surfExponent = assumptions.value("surf_exponent", config.surfExponent);
    config.surfReflectance =
        assumptions.value("surf_reflectance", config.surfReflectance);

    // ========================================================
    // ASPECT RCS (EXT-ASPECT)
    // ========================================================

    if (j.contains("aspect_rcs")) {
        const auto& aspect = j.at("aspect_rcs");

        const auto readTable = [](const nlohmann::json& rows) {
            AspectRcsConfig::Table table;
            for (const auto& row : rows) {
                table.emplace_back(row.at(0).get<double>(), row.at(1).get<double>());
            }
            return table;
        };

        if (aspect.contains("default")) {
            config.aspectRcs.defaultTable = readTable(aspect.at("default"));
        }

        if (aspect.contains("models")) {
            for (const auto& item : aspect.at("models").items()) {
                config.aspectRcs.models[item.key()] = readTable(item.value());
            }
        }
    }

    // ========================================================
    // WEATHER (EXT-WEATHER)
    // ========================================================

    if (j.contains("weather")) {
        const auto& weather = j.at("weather");
        WeatherConfig& w = config.weather;

        w.enabled = weather.value("enabled", w.enabled);
        w.gasDbPerKm = weather.value("gas_db_per_km", w.gasDbPerKm);
        w.rainRateMmH = weather.value("rain_rate_mm_h", w.rainRateMmH);
        w.rainK = weather.value("rain_k", w.rainK);
        w.rainAlpha = weather.value("rain_alpha", w.rainAlpha);
        w.fogLiquidWaterGM3 =
            weather.value("fog_liquid_water_g_m3", w.fogLiquidWaterGM3);
        w.fogTemperatureC = weather.value("fog_temperature_c", w.fogTemperatureC);
    }

    // ========================================================
    // DOPPLER RANGE BIAS (EXT-DOPPLER)
    // ========================================================

    if (j.contains("doppler")) {
        const auto& doppler = j.at("doppler");
        DopplerConfig& d = config.doppler;

        d.enabled = doppler.value("enabled", d.enabled);
        d.sweep = doppler.value("sweep", d.sweep);
        d.chirpDurationS = doppler.value("chirp_duration_s", d.chirpDurationS);
        d.bandwidthHz = doppler.value("bandwidth_hz", d.bandwidthHz);
    }

    // ========================================================
    // MULTIPATH (EXT-MPATH)
    // ========================================================

    if (j.contains("multipath")) {
        const auto& multipath = j.at("multipath");
        MultipathConfig& m = config.multipath;

        m.enabled = multipath.value("enabled", m.enabled);
        m.maxBounces = multipath.value("max_bounces", m.maxBounces);
        m.objectReflectionPower =
            multipath.value("object_reflection_power", m.objectReflectionPower);
        m.seaMirror = multipath.value("sea_mirror", m.seaMirror);
        m.seaRadarHeightM = multipath.value("sea_radar_height_m", m.seaRadarHeightM);
        m.seaPermittivityRe =
            multipath.value("sea_permittivity_re", m.seaPermittivityRe);
        m.seaPermittivityIm =
            multipath.value("sea_permittivity_im", m.seaPermittivityIm);
        m.seaRmsHeightM = multipath.value("sea_rms_height_m", m.seaRmsHeightM);
        m.polarisation = multipath.value("polarisation", m.polarisation);
    }

    // ========================================================
    // NUMERICAL SAMPLING
    // ========================================================

    const auto& sampling = j.at("numerical_sampling");

    config.horizontalSamples =
        sampling.at("horizontal_samples").get<std::size_t>();

    config.verticalSamples = sampling.at("vertical_samples").get<std::size_t>();

    config.horizontalSampleSpanDeg =
        sampling.at("horizontal_half_span_deg").get<double>();

    config.verticalSampleSpanDeg =
        sampling.at("vertical_half_span_deg").get<double>();

    config.samplingMode = sampling.value("mode", config.samplingMode);

    config.targetRaySpacingM =
        sampling.value("target_ray_spacing_m", config.targetRaySpacingM);

    config.maxTargetedRaysPerAzimuth = sampling.value(
        "max_rays_per_azimuth", config.maxTargetedRaysPerAzimuth);

    // ========================================================
    // NOISE
    // ========================================================

    if (j.contains("intensity_mapping")) {
        const auto& mapping = j.at("intensity_mapping");

        config.intensityMapping.dbPerCount =
            mapping.value("db_per_count", config.intensityMapping.dbPerCount);

        config.intensityMapping.dbOffset =
            mapping.value("db_offset", config.intensityMapping.dbOffset);
    }

    if (j.contains("noise")) {
        const auto& noise = j.at("noise");

        config.noise.model = noise.value("model", std::string("none"));

        config.noise.seed = noise.value("seed", std::uint64_t{0});

        if (noise.contains("parameters")) {
            for (const auto& item : noise.at("parameters").items()) {
                config.noise.parameters[item.key()] =
                    item.value().get<double>();
            }
        }
    }

    // ========================================================
    // SEA CLUTTER
    // ========================================================

    if (j.contains("clutter")) {
        const auto& clutter = j.at("clutter");
        ClutterConfig& c = config.clutter;

        c.model = clutter.value("model", c.model);
        c.seaState = clutter.value("sea_state", c.seaState);
        c.polarisation = clutter.value("polarisation", c.polarisation);
        c.windFromDeg = clutter.value("wind_from_deg", c.windFromDeg);
        c.distribution = clutter.value("distribution", c.distribution);
        c.kShape = clutter.value("k_shape", c.kShape);
        c.textureCellM = clutter.value("texture_cell_m", c.textureCellM);
        c.textureDriftMps = clutter.value("texture_drift_mps", c.textureDriftMps);
        c.sigma0OffsetDb = clutter.value("sigma0_offset_db", c.sigma0OffsetDb);
        c.seaSurfaceZM = clutter.value("sea_surface_z_m", c.seaSurfaceZM);
        c.seed = clutter.value("seed", c.seed);
    }

    return config;
}

}  // namespace fmcw_radar
