# FMCW radar configurations — reference notes

The radar reads **one file**: `radar.json` (this folder). Edit it, save,
respawn the vessel. No rebuild.

Section numbers (§) refer to the lit review *Radar Simulation
Methodologies for Maritime Vessel Perception*; table numbers to its
Tables 4 and 5.

The sim log confirms what was loaded:

```
FmcwRadarSensor [...]: configuration "<name>" from .../radar.json
FmcwRadarSensor [...]: measurement=direct, phase=..., accumulation=..., psf=...
```

An invalid combination is refused and the radar does not start:

```
FmcwRadarSensor [...]: failed to create radar: Invalid radar config: <reason>
```

---

## Rules that apply to every version

| Rule | Why |
|---|---|
| `"accumulation": "coherent"` needs `"phase": true` | coherent sum needs a phase (SRS 6.2) |
| `"accumulation": "max"` needs `"psf": "none"` | max is only defined for direct cells (RadaRays) |
| `"antenna" → "model": "constant"` needs spans ≤ half the beamwidths (0.9 / 8.0) | otherwise every extra ray gets full gain and the beam silently widens |
| `"mas10_estimated"` antenna should use `"horizontal_half_span_deg": 6.0` | the table dims the edge rays to sidelobe level; 0.9 would cut the sidelobes off |
| Change **one** thing at a time and compare against V0 | §5.3 / §6.4: each extension is evaluated on its own |

---

## V0 — baseline

§5.2, Table 4 "Baseline". First-hit rays, constant gain, constant
σ_base, `floor(R/ΔR)` binning, powers summed, no noise.

```jsonc
"antenna":                { "model": "constant",
                            "horizontal_beamwidth_deg": 1.8,
                            "vertical_beamwidth_deg": 16.0 },
"simulation_assumptions": { "scattering_model": "constant_rcs",
                            "constant_rcs_m2": 10.0 },        // σ_base
"numerical_sampling":     { "horizontal_half_span_deg": 0.9,
                            "vertical_half_span_deg": 8.0 },
"measurement":            { "model": "direct", "phase": false,
                            "accumulation": "sum", "psf": "none" },
"noise":                  { "model": "none" }
```

What to expect: close targets (≈10 m) are thin outlines of the hull —
correct for first-hit rays and 0.155 m bins. No speckle.

Check: one target at 100 m then 200 m → same bearing, right range,
about **12 dB weaker** at 200 m (≈ 24 counts at 0.5 dB/count).

---

## V0 + EXT-ANT + measured PSF + EXT-SURF, targeted rays (current `radar.json`)

The previous version plus two changes tested in `~/lotusim_ws/radar_lab`
(an offline copy of this library with a Gazebo-free bench, compared with
the MAS10 recordings):

```jsonc
"simulation_assumptions": { "scattering_model": "surf", "surf_diffuse": 0.05,
                            "surf_specular": 1.0, "surf_exponent": 32.0,
                            "surf_reflectance": 1.0, ... },
"numerical_sampling":     { ..., "mode": "targeted", "target_ray_spacing_m": 0.1,
                            "max_rays_per_azimuth": 10000 }
```

**EXT-SURF** (lit review §5.3.1 eq. 47–48): each ray returns
σᵢ = η Rᵢ² dΩᵢ with η = R_eff [A + D cosⁿα], α the angle between the
ray and the surface normal. RCS now comes from the geometry: it changes
with heading and size, and does not depend on the ray count.

| Commando, same side at every range | dB per doubling of range |
|---|---|
| `constant_rcs` (V0) | −17 to −18 |
| `surf` | −11 to −12 |
| physics, target smaller than the beam (R⁻⁴) | −12 |
| real harbour ships (AIS-matched) | −9 to −11 |

n = 32 is fitted: with the measured PSF it gives a tower range response
of 0.47 / 1.24 / 2.79 m at −3 / −10 / −20 dB (real 0.47 / 1.24 / 2.48 m).
A = 0.05 is a guess. **R_eff = 1 is not calibrated**: the 28 m ship in
the fog recording reads like ~1000 m² (Skolnik's rule gives ~1300 m²),
while a 28 m stand-in gives ~1–20 m², so ships are likely 10–30× too
dim. That estimate rests on the 5.2e-19 W noise level, which was fitted
to the datasheet, not measured.

**Targeted rays** (`sampling/TargetedSampler`): the fixed grid sends
1.78 M rays per rotation and 99.9 % miss; a boat at 800 m gets a handful,
so its brightness jumps ±3–4 dB. Targeted mode lays rays only over each
target's bounding sphere inside the same ±2.7° × ±8° window, 0.1 m apart
on the target at any range, never coarser than the grid. The adapter
supplies the spheres (`FmcwRadarSensor::targetBounds`, one per collision
in scope and within range).

| 4 commandos, one rotation | rays | time | error vs 15.5 M-ray grid, 100 / 400 / 800 m |
|---|---|---|---|
| grid 55 × 81 | 1,782,000 | 0.77 s | 0.3 / 1.5 / 8 dB |
| targeted 0.1 m | 127,213 | 0.08 s | 0.2 / 0.2 / 2.9 dB |

`max_rays_per_azimuth` keeps big targets close in affordable: above it
the spacing on every target widens by the same factor.

Not covered: real wind-turbine towers fade more slowly with range than
any version (−6 vs −10 dB per doubling); unexplained.

---

## V0 + EXT-ANT + measured PSF

The two extensions the MAS10 recordings support
(`tools/point_response.py` on the offshore-windfarm and harbour files):

```jsonc
"antenna":            { "model": "mas10_estimated", ... },
"numerical_sampling": { "horizontal_half_span_deg": 2.7, "vertical_half_span_deg": 8.0,
                        "horizontal_samples": 55, "vertical_samples": 81 },
"measurement":        { "model": "direct", "phase": false,
                        "accumulation": "sum", "psf": "mas10_measured" }
```

Measured point-target response vs model (dB relative to peak):

| | ±1 cell | ±2 cells | ±3 cells |
|---|---|---|---|
| azimuth, real (0.9° cells) | −6 / −7 | −28 / −29 | −42 (background) |
| azimuth, V0 box | 0 | −∞ | −∞ |
| azimuth, `mas10_estimated` | −5.5 | −30.6 | −59 |
| range, real (0.155 m bins) | −1.5 / −2.5 | −5.5 / −9 | −8.5 / −14 |
| range, V0 | −∞ | −∞ | −∞ |
| range, `hann` (967 MHz) | −6 | −31 | −41 |
| range, `mas10_measured` | −2.0 | −7.2 | −9.2 |

`mas10_measured` (signal/MeasuredRangePsf.hpp) is the median range profile
of 497 isolated windfarm returns, symmetrised, cut at the background
(±19 bins ≈ ±3 m), energy-normalised (the peak bin keeps −5.1 dB of a
return's power). It is a power response: noncoherent only.

Note: `constant_rcs` shares σ_base over the sampled window, so the wider
±2.7° window makes each ray's share 3× smaller than V0's ±0.9°. Small
targets come out about 5 dB dimmer; absolute brightness is not
calibrated yet.

Ray cost: 55 × 81 = 4455 rays per azimuth (V0 61 × 9 = 549).

---

## V0 + max accumulation (RadaRays-style comparison)

Table 4 / BIN-3. Keeps the strongest return per cell instead of the sum.

```jsonc
"measurement": { "model": "direct", "phase": false,
                 "accumulation": "max", "psf": "none" }
```

Expect: similar picture, lower intensity where many rays hit one cell
(large flat faces).

---

## V0 + EXT-PSF Hann (sensor spreading, noncoherent)

§5.3.8 eq. 66, I = x ∗ X, range only (beam sampling already spreads in
azimuth). x = |H|² of a periodic Hann window over an FMCW range FFT;
total power of each return is kept.

```jsonc
"measurement": { "model": "direct", "phase": false,
                 "accumulation": "sum", "psf": "hann" }
```

Uses the `"waveform"` block (bandwidth, chirp, FFT size). Caveat: Hann
is an assumption — the real MAS10 PSF should be measured (§6.2, RadSimReal).

Expect: returns smeared over a few range bins (~±2 bins main lobe).

---

## V0 + EXT-NOISE (receiver noise)

§5.3.9 eq. 69, I → I + N. Exponential per-bin noise power, seeded
(REP-1).

```jsonc
"noise": { "model": "thermal", "seed": 1,
           "parameters": { "power_w": 5.2e-19,
                           "temperature_offset_db": 0.0 } }
```

`power_w` 5.2e-19 W (−182.8 dBW) was fitted so a 25 m² reflector gives
the datasheet SNR (61 / 50 / 38.5 dB at 100 / 200 / 400 m) **with the
MAS10 antenna and power**. Test conditions behind that SNR are unknown,
so treat it as ± a few dB. `temperature_offset_db`: ±2 covers the
≈4 dB spread over −20…55 °C.

Expect: faint speckle everywhere; distant weak targets fade into it.
The PPI scales brightness as "dB above noise" when noise is on.

---

## V0 + EXT-ANT (MAS10 antenna pattern)

§5.3.6, G → G(θ, φ). Tables read by eye from the CST far-field cuts
(30.2 dBi directivity, 1.9° / 15.7° at −3 dB, −29 dB / −11.6 dB sidelobes).

```jsonc
"antenna":            { "model": "mas10_estimated",
                        "horizontal_beamwidth_deg": 1.9,
                        "vertical_beamwidth_deg": 15.7 },
"numerical_sampling": { "horizontal_half_span_deg": 6.0,   // must change with it
                        "vertical_half_span_deg": 8.0 }
```

Caveat: tables are estimates, not CST numbers; vertical sampling stays
±8° (spec), so the ±25° sidelobe is not traced.

Expect: slightly wider, tapered targets in azimuth; very strong close
targets show faint sidelobe arcs.

---

## V0 + EXT-PHASE + EXT-COHERENT (direct cells)

§5.3.5 eq. 60 and 62. Each return gets phase φ = −4πR/λ; returns in
the same cell are added as complex values, I = |Σ z|².

```jsonc
"measurement": { "model": "direct", "phase": true,
                 "accumulation": "coherent", "psf": "none" }
```

`"phase": true` with `"accumulation": "sum"` is allowed but changes
nothing (phase alone does not alter power).

Caveat: λ ≈ 3.9 mm, so with first-hit rays the interference pattern
depends on how many rays are fired — partly a sampling artefact.
Physically meaningful mainly together with multipath (not built yet).

Expect: speckly, flickering target intensity; cells can cancel.

---

## V0 + PHASE + COHERENT + PSF (coherent spreading)

§5.3.8 eq. 67–68, I = |h ∗ Z|² — the Fourier Tracing approach.
Shorthand: `"model": "fmcw_hann_coherent"` sets all three.

```jsonc
"measurement": { "model": "direct", "phase": true,
                 "accumulation": "coherent", "psf": "hann" }
```

Same caveat as above.

---

## V0 + EXT-CLUTTER (statistical sea clutter, off by default)

§5.3.9, Table 5: I ← I + C_sea after measurement (before noise). No sea
surface is ray traced; ship returns are unchanged, clutter is added on top.

```jsonc
"clutter": { "model": "sea_git", "sea_state": 3, "polarisation": "H",
             "wind_from_deg": 0.0, "distribution": "k", "k_shape": 0.5,
             "texture_cell_m": 10.0, "texture_drift_mps": 3.0,
             "sigma0_offset_db": 0.0, "sea_surface_z_m": 0.0, "seed": 2 }
```

Per range bin at range R, radar height h (= radar world z − `sea_surface_z_m`):

1. Grazing angle ψ = asin(h/R); patch area A = R·θ_az·ΔR / cos ψ. The patch
   is lit only if −ψ is inside the sampled vertical beam (±8°), with
   antenna gain g(0, −ψ).
2. Mean reflectivity σ⁰ from the **GIT model** (Horst, Dyer & Tuley 1978,
   as in Gregers-Hansen & Mital, NRL/MR/5310--12-9346, App. A): sea
   state → wind speed → wave height, grazing angle, polarisation, wind
   direction. Stated for 1–100 GHz, 0.1–10° grazing.
3. Mean power P_c = Pt G² g² λ² σ⁰ A / ((4π)³ R⁴).
4. Fluctuation C = P_c · τ · s: speckle s exponential (new every scan);
   texture τ gamma(ν = `k_shape`, mean 1), a smooth random field fixed to
   the sea surface (patch size `texture_cell_m`) drifting downwind at
   `texture_drift_mps`. `"distribution": "rayleigh"` drops τ.

At 76.5 GHz, sea state 3, h = 2 m: σ⁰ ≈ −36 dB at 50 m, −38 dB at 100 m,
−43 dB at 300 m; mean clutter ≈ −166 / −176 / −195 dBW. Clutter is not lit
inside 14.4 m (below the ±8° beam).

Assumptions to replace with recorded MAS10 sea data: `k_shape` (0.5 is a
spiky guess; high-resolution W-band clutter is reported long-tailed),
`texture_*`, `sigma0_offset_db` (one 94 GHz study reports mean ≈ −30 dB
at sea state 3 and 2°, about 6 dB above GIT), polarisation (not in the
MAS10 datasheet). Not modelled: shadowing behind ships, earth curvature,
platform tilt, Doppler.

---

## Extensions added 2026-11 (built, all off in `radar.json`)

Branch `radar-extensions`, one commit each. With every switch off the output is
bit-identical to the previous version (`test/test_regression.cpp`: FNV hash of
every bin over 6 configurations, baseline recorded before the work). Not yet
tested in Gazebo. Results note: `~/lotusim_ws/radar_lab/results/extensions_2026-11/`.

| Extension | Module | Switch | Source of the numbers | Assumptions / limits |
|---|---|---|---|---|
| EXT-WEATHER | M2.2 | `weather.enabled` | gas 0.35 dB/km (ITU-R P.676, user's itur run); rain k 1.1253 α 0.7188 H (P.838-3); fog K_l double-Debye (P.840), 2.896 at 15 °C — **computed, matches itur** | α uniform along the path; no rain clutter (backscatter); clutter gets the same loss |
| EXT-DOPPLER | M2.2 | `doppler.enabled` | ΔR = f_c v_r T / B (Richards 2014) | **chirp 1.25 ms, B 967 MHz, sweep "up" all assumed** (MAS10 unknown); bin only, power at true R; velocity from the adapter (physics plugin's base-link velocity), 0 for static models |
| EXT-ASPECT | M2.1 | `scattering_model: aspect_rcs` | σ(ψ) table per model; ψ from the vessel origin; w_i/Σw_j per vessel per azimuth (eq. 5.18) | **default table is a 100 m² placeholder**; bow = model +X; tables from `radar_lab/aspect_tool` inherit SURF's (uncalibrated) level; refused with multipath |
| EXT-MPATH | M2.2 | `multipath.enabled` | mirror bounces (user's adaptation of eqs. 5.19–5.21); sea ε 9.50 − j18.39 (ITU-R P.527-6, 76.5 GHz, 20 °C, 35 ppt — **computed**) | object reflection 0.8 **assumed**; flat sea under a level radar; object-object paths one way only (up to 3 dB low); no diffraction; no Doppler on bounced returns; SURF bistatic = Blinn-Phong half vector (our addition) |

Results worth knowing:
- 20 mm/h rain costs 19.4 dB two-way over 1 km; dry gas only 0.7 dB.
- A 10 m/s receding target moves 0.99 m (6.4 bins) with the assumed chirp.
- Commando σ(ψ) from SURF at 300 m: 0.6–6.8 m², peaks broadside (90°) and bow-on.
- At 77 GHz a 0.1 m RMS sea removes the sea mirror above ~0.5° grazing
  (power factor 4e-4 at 0.5°, 3e-14 at 1°); with a 2 m mount that is beyond
  ~230 m only, i.e. sea multipath can only matter near maximum range.
- Cost on the box test scene: multipath 2 bounces +34 %, 3 bounces +44 %,
  2 + smooth sea +127 % per rotation.

## Not built yet (Table 5)

| Extension | § | Would need |
|---|---|---|
| EXT-GEOM | 5.3.2 | detailed meshes (works today with any mesh collision) |

---

## Known scene limits (any version)

- Rays only hit `<collision>` geometry, and only **box** or **mesh**
  shapes. Cylinders/spheres are invisible (the log warns).
- Meshes with holes let rays through (the log warns with the edge count).
- `fremm` and `landscape` have no collision geometry → invisible.
- The radar ignores its own vessel; the sea is never ray traced (SCN-5) —
  sea return only comes from the statistical EXT-CLUTTER.
- The radar height comes from its `<pose>` in the vessel SDF
  (bluerov2_heavy: 2 m above the origin).
