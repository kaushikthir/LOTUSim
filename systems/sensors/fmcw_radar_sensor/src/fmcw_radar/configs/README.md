# radar.json — what each setting does

Every FMCW radar reads `radar.json` (this folder) when it spawns. Edit, save,
respawn the vessel; no rebuild. The start-up log prints the `name` and every
loaded setting. Bad combinations are refused with `Invalid radar config: ...`.

To try a config without editing this one: `export FMCW_RADAR_CONFIG=/path/to/test.json`.

"Used in" paths are relative to `fmcw_radar_sensor/src/fmcw_radar/src/`
unless marked *adapter* (`fmcw_radar_sensor.cpp`) or *PPI*
(`fmcw_radar_marine_ppi.cpp`). Every key is also read by `config/ConfigLoader.cpp`
and checked by `config/ConfigValidation.cpp`.

## Things you might change

| Key | Current | What it does | Options | Used in |
|---|---|---|---|---|
| `name` | — | label shown in the log | any text | *adapter* |
| `antenna.model` | `mas10_estimated` | beam shape | `constant` (V0), `mas10_estimated` | `antenna/TabulatedAntennaPattern.cpp` |
| `scattering_model` | `surf` | how strongly a hit reflects | `constant_rcs` (V0), `surf` | `scattering/SurfScatter.cpp`, `scattering/ConstantRcsScatter.cpp` |
| `surf_reflectance` | 1.0 | overall target brightness (not calibrated) | > 0; 10 = 10× brighter | `scattering/SurfScatter.cpp` |
| `surf_exponent` | 32 | narrowness of the face-on reflection | ≥ 0 | `scattering/SurfScatter.cpp` |
| `surf_diffuse` | 0.05 | weak glow from any angle (guess) | ≥ 0 | `scattering/SurfScatter.cpp` |
| `surf_specular` | 1.0 | strength of the face-on reflection | ≥ 0 | `scattering/SurfScatter.cpp` |
| `constant_rcs_m2` | 10 | target size for `constant_rcs` only | m² | `scattering/ConstantRcsScatter.cpp` |
| `numerical_sampling.mode` | `targeted` | where rays go | `grid`, `targeted` | `fmcw_radar.cpp`, `sampling/TargetedSampler.cpp` |
| `target_ray_spacing_m` | 0.1 | ray spacing on each target (targeted) | larger = faster, rougher | `sampling/TargetedSampler.cpp` |
| `max_rays_per_azimuth` | 10000 | ray budget (targeted) | > 0 | `sampling/TargetedSampler.cpp` |
| `measurement.psf` | `mas10_measured` | range smear | `none`, `hann`, `mas10_measured` | `signal/FmcwRangeProcessor.cpp`, `signal/MeasuredRangePsf.hpp` |
| `measurement.accumulation` | `sum` | how returns in a cell combine | `sum`, `max`, `coherent` | `signal/FmcwRangeProcessor.cpp`, `output/DirectRangeMeasurement.cpp` |
| `measurement.phase` | false | keep wave phase (needed by `coherent`) | true/false | `signal/FmcwRangeProcessor.cpp` |
| `measurement.model` | `direct` | `fmcw_hann_coherent` = phase + coherent + hann | `direct`, `fmcw_hann_coherent` | `config/ConfigValidation.cpp` |
| `noise.model` | `none` | receiver noise | `none`, `thermal` | `noise/ThermalNoise.cpp`; level also used by *PPI* |
| `noise.parameters.power_w` | 5.2e-19 | mean noise per cell (fitted to datasheet SNR) | W | `noise/ThermalNoise.cpp` |
| `noise.parameters.temperature_offset_db` | 0 | noise shift; ±2 covers −20…55 °C | dB | `noise/ThermalNoise.cpp` |
| `noise.seed` | 1 | random seed (repeatable runs) | integer | `noise/ThermalNoise.cpp` |
| `clutter.model` | `none` | sea clutter | `none`, `sea_git` | `clutter/SeaClutter.cpp` |
| `intensity_mapping.db_offset` | −192 | power at count 0 (shifts display level) | dBW | `output/IntensityMapping.cpp`, *PPI* |

## Leave as is (MAS10 hardware or measured)

| Key | Current | What it is | Used in |
|---|---|---|---|
| `sensor.carrier_frequency_hz` | 76.5e9 | radio frequency | `response/RadarReturnModel.cpp`, `signal/FmcwRangeProcessor.cpp` |
| `sensor.max_range_m` | 1000 | longest range | `scan/BeamGeometry.cpp`, `output/RangeBinner.cpp`, *adapter* |
| `sensor.range_bin_size_m` | 0.155 | range cell (measured) | `output/RangeBinner.cpp`, `signal/FmcwRangeProcessor.cpp` |
| `sensor.azimuth_count` | 400 | look directions per turn (measured) | `scan/ScanController.cpp`, *adapter* |
| `sensor.rotation_rate_hz` | 2 | turns per second (measured) | `scan/ScanController.cpp`, *adapter* |
| `transmit_power_w` | 3.8e-4 | Pt = datasheet EIRP / G | `response/RadarReturnModel.cpp` |
| `boresight_gain_linear` | 1047 | antenna gain G (30.2 dBi, CST) | `response/RadarReturnModel.cpp` |
| `antenna.*_beamwidth_deg` | 1.8 / 16 | only for `constant` antenna and sea clutter | `config/ConfigValidation.cpp`, `clutter/SeaClutter.cpp` |
| `horizontal_half_span_deg` / `vertical_half_span_deg` | 2.7 / 8 | ray window (≤ 0.9 / 8 with `constant` antenna) | `sampling/GridBeamSampler.cpp`, `sampling/TargetedSampler.cpp` |
| `horizontal_samples` / `vertical_samples` | 55 / 81 | grid rays; in targeted mode only the coarsest step | `sampling/GridBeamSampler.cpp` |
| `intensity_mapping.db_per_count` | 0.5 | dB per count (measured) | `output/IntensityMapping.cpp`, *PPI* |
| `clutter.*` (other keys) | — | sea clutter tuning, unused while off | `clutter/SeaClutter.cpp` |
| `waveform.*` | — | only for `psf: hann` | `signal/FmcwRangeProcessor.cpp` |

## Extensions added 2026-11 (all off; each has its own switch)

With every switch below off, the output is bit-identical to the version
before they were added (checked by `test/test_regression.cpp`).

| Key | Default | What it does | Options | Used in |
|---|---|---|---|---|
| `weather.enabled` | false | rain / fog / gas weaken every path (EXT-WEATHER) | true/false | `propagation/AtmosphericPropagation.cpp`, `clutter/SeaClutter.cpp` |
| `weather.gas_db_per_km` | 0.35 | oxygen + water vapour, one way | dB/km; 0.35 normal, 0.96 humid tropics (ITU-R P.676) | same |
| `weather.rain_rate_mm_h` | 0 | rain rate | mm/h; 5 moderate, 20 heavy | same |
| `weather.rain_k` / `rain_alpha` | 1.1253 / 0.7188 | rain law k·R^α at 76.5 GHz (ITU-R P.838-3) | H as given; V 1.1208 / 0.7082 | same |
| `weather.fog_liquid_water_g_m3` | 0 | fog water content | g/m³; 0.05 moderate, 0.5 thick | same |
| `weather.fog_temperature_c` | 15 | fog temperature (ITU-R P.840) | −40…50 °C | same |
| `scattering_model: aspect_rcs` | (`surf`) | one RCS per vessel from its viewing angle, shared over its rays (EXT-ASPECT); replaces `surf`, never combined | `surf`, `constant_rcs`, `aspect_rcs` | `scattering/AspectRcsScatter.cpp`, `fmcw_radar.cpp` |
| `aspect_rcs.default` | 100 m² flat | σ(ψ) table [[deg, m²], …] for unlisted models; **placeholder** | 0 = bow-on, 180 = stern-on | `scattering/AspectRcsScatter.cpp` |
| `aspect_rcs.models` | {} | per-model tables, by Gazebo model name, then asset name; make one with `radar_lab/aspect_tool` | | same |
| `multipath.enabled` | false | rays bounce like mirrors; last surface echoes back directly and via the sea (EXT-MPATH) | true/false; not with `aspect_rcs` | `path/MultipathTracer.cpp`, `fmcw_radar.cpp` |
| `multipath.max_bounces` | 2 | surfaces per path, first hit included (1 = same as off) | 1–6 | same |
| `multipath.object_reflection_power` | 0.8 | power kept per object bounce (**assumption**) | 0–1 | same |
| `multipath.sea_mirror` | false | flat sea mirror under a level radar | true/false | same |
| `multipath.sea_radar_height_m` | 0 | radar height if the scene gives none | m | same |
| `multipath.sea_permittivity_re` / `_im` | 9.50 / 18.39 | sea water ε (ITU-R P.527-6, 76.5 GHz, 20 °C, 35 ppt) | | same |
| `multipath.sea_rms_height_m` | 0.1 | wave roughness; at 77 GHz even 0.1 m removes the mirror except at very low grazing | m | same |
| `multipath.polarisation` | `H` | sea Fresnel polarisation (MAS10 unknown) | `H`, `V` | same |
| `doppler.enabled` | false | moving targets shift in range: ΔR = f_c·v_r·T/B (EXT-DOPPLER) | true/false | `signal/DopplerRangeBias.cpp`, `fmcw_radar.cpp`; velocity from *adapter* |
| `doppler.sweep` | `up` | chirp direction (MAS10 unknown) | `up` (away = farther), `down`, `triangle` (no shift) | `signal/DopplerRangeBias.cpp` |
| `doppler.chirp_duration_s` | 0.00125 | chirp length T (MAS10 unknown; upper bound) | s | same |
| `doppler.bandwidth_hz` | 9.67e8 | sweep bandwidth B (from 0.155 m bins) | Hz | same |

## Refused combinations

- `coherent` without `phase: true`
- `max` with any `psf` other than `none`
- `mas10_measured` with `coherent`
- `constant` antenna with spans wider than 0.9 / 8
- `multipath.enabled` with `scattering_model: aspect_rcs` (aspect RCS is already the whole vessel)

## Back to V0

`antenna.model: constant`, spans `0.9` / `8.0`, `scattering_model: constant_rcs`,
`mode: grid`, `psf: none`.

Version history and lab results: `CONFIG_NOTES.md`.
