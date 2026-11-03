# Development objectives

Taken from the user's lit review, *Radar Simulation Methodologies for
Maritime Vessel Perception*: §2 Problem Statement, §6 Proposed Solution (Tables 4 and 5),
§7 Future Work (milestones M1–M8). The status of each objective was checked
against the code on 2026-10-26.

Status key: **done** · **partial** · **built, off** (code exists but is
switched off in `radar.json`) · **open** (not built) · **deferred** (out of
scope unless validation shows it's needed).

## The question the software has to answer

> Which radar-modelling components are necessary to generate MAS10-like
> range–azimuth intensity measurements that reproduce the behaviours
> relevant to maritime vessel detection and tracking, while remaining
> computationally practical for a multi-radar simulation?

So the software is a **test rig**. Every effect is a module that can be
switched on or off on its own. Each one stays only if it makes the output
noticeably closer to the real MAS10, or improves detection and tracking,
and is worth what it costs. The aim is the cheapest configuration that's
good enough, not the most detailed one.

Use case: more than 20 vessels in crossing encounters, each of which may
run its own radar. Downstream, a detector and tracker must find vessels,
estimate where they are, tell neighbouring vessels apart and keep tracks.

---

## Module plan (from the user, 2026-10-28)

The user's layout of the simulator as milestones and switches, copied
verbatim. "Pick one" = mutually exclusive; `[ ]` = independent on/off.

```
M2 – Base
  Scan, beam, first-hit rays, basic return, range–azimuth output, lab scene

M2.1 – Target (each ray hit)
  Pick one:
    ( ) Surface response
        Brightness per hit, based on how directly that surface faces the radar
    ( ) Aspect RCS
        One brightness for the whole ship, based on viewing angle
  On/off:
    [ ] Detailed vessel geometry
        Finer ship mesh, so rays hit more realistic surfaces
    [ ] Detailed antenna response
        Uses the real MAS10 beam pattern instead of constant gain

M2.2 – Path (each ray path)
  On/off:
    [ ] Multipath
        Rays keep bouncing (e.g. deck–wall, hull–water corners)
    [ ] Doppler range bias
        Moving targets appear slightly shifted in range
    [ ] Weather attenuation
        Rain/fog weakens the signal along each path
    [ ] Phase
        Each return carries a wave phase, not just power
        └─ [ ] Coherent interference   (only if Phase is on)
               Returns in the same cell add/cancel like waves, giving speckle

M2.3 – Image (binned image)
  On/off:
    [ ] Sensor spreading (PSF)
        Blurs each return into neighbouring cells, like the real radar
    [ ] Sea clutter
        Adds returns from the sea surface
    [ ] Receiver noise
        Adds background noise to the image

Later
  On/off:
    [ ] Own-ship roll / pitch
        Tilts the beam with the radar vessel's motion
```

Mapping to the tables below: M2 = B · M2.1 = D2/D1, D3, D9 ·
M2.2 = D5, D6, D10, D7 → D8 · M2.3 = D11, D13, D12 · Later = D4.
"M2" here is the user's numbering, not the lit review's M2 (validation framework).

---

## A. Output contract (review §2.2)

| # | Objective | Status | Evidence / gap |
|---|---|---|---|
| A1 | Output is I(R, θ, t): one message per azimuth containing range bins, azimuth, intensity and timestamp t_k | **done** | `lotusim_sensor_msgs/RadarAzimuth.msg` |
| A2 | Match the MAS10 structure: 400 azimuths, 2 Hz, 0.155 m bins, 1000 m, 8-bit counts at 0.5 dB/count | **done** | `radar.json`; 0.5 dB/count is **measured** from the recordings |
| A3 | No ground truth in the output (no vessel IDs, true positions or velocities) | **done** | message has intensities only; the PPI target list is derived from the image |
| A4 | Raw FMCW samples and Doppler are **not** outputs | **done** | by design |

## B. Baseline model (review §6.2, Table 4 "Baseline")

Chain: 3D scene → rotating scan / beam → first-hit rays → return power →
range–azimuth bins → power sum → I(R, θ, t).

| # | Objective | Status | Evidence / gap |
|---|---|---|---|
| B1 | Rotating scan: θ_k = 2πk/N_θ, t_k = t₀ + k/(N_θ f_rot) | **done** | adapter schedules each azimuth when its t_k is reached |
| B2 | Scene state (own ship and targets) taken at t_k | **partial** | uses poses from the current sim step, with no interpolation to the exact t_k; the error is under one sim step, not yet quantified |
| B3 | Finite beam sampled in 2D, ray weights sum to 1 | **done** | grid sampler (V0) and targeted sampler (current) |
| B4 | First hit, giving visibility and occlusion | **done** | BVH tracer in the adapter |
| B5 | Vessel geometry from SDF (primitives or mesh), with open meshes checked | **done** | adapter warns on open meshes and on unsupported shapes |
| B6 | Sea surface gives no return in the baseline | **done** | sea returns live only in the clutter module |
| B7 | Return power P = w·Pt·G²·λ²·σ_base / ((4π)³R⁴) | **done** | `constant_rcs` scattering + `constant` antenna = V0 |
| B8 | Direct cell assignment floor(R/ΔR), noncoherent power sum | **done** | `FmcwRangeProcessor`, accumulation `sum` |
| B9 | Baseline can be run as a reference at any time | **done** | V0 settings documented in `CONFIG_NOTES.md` |

## C. Sensor calibration (review §7.4 step 3)

| # | Objective | Status | Evidence / gap |
|---|---|---|---|
| C1 | Return-strength scaling: absolute vessel brightness matches the MAS10 | **open (top priority)** | sim ships **estimated** 10–30× too faint; SURF reflectance not fitted. See `todo.md` #1 |
| C2 | Measurement spreading (range PSF) | **done** | `mas10_measured` PSF, **measured** from windfarm towers |
| C3 | Background noise level and its rise with range | **partial** | thermal noise built (5.2e-19 W, **derived** by fit to the Navtech SNR figures); range-dependent gain not modelled |
| C4 | Intensity mapping to counts (dB offset) | **partial** | 0.5 dB/count **measured**; offset −192 dBW chosen by the user, not fitted |
| C5 | Sea-clutter parameters | **built, off** | low priority by user choice |

## D. Incremental extensions (review §6.3, Table 5)

Each can be switched on or off on its own (where dependencies allow) so
that its contribution can be measured separately.

| # | Extension | Status | Evidence / gap |
|---|---|---|---|
| D1 | Aspect-dependent vessel RCS σ(ψ), one value per vessel spread over its hits | **built, off** (2026-11-03) | `scattering_model: aspect_rcs`; default table a 100 m² **placeholder**; `radar_lab/aspect_tool` makes σ(ψ) from a mesh via SURF (commando 0.6–6.8 m²); still needs 76.5 GHz RCS data to calibrate |
| D2 | Local surface response η = R_eff[A + D cosⁿα] (EXT-SURF) | **done, uncalibrated** | `surf` in use; review says D1 and D2 are alternatives, never combined. Our σ = η·R²·dΩ is our own step (see `context.md` → SURF) |
| D3 | Detailed vessel geometry | **partial** | depends on each model's collision mesh; detail vs cost not evaluated |
| D4 | Own-ship roll / pitch | **partial** | radar is fixed to the hull, so it already tilts if the hull rolls. Test scenes have no waves (no xdyn), so this is untested |
| D5 | Multipath (bounces, bistatic path power) | **built, off** (2026-11-03) | `multipath`: mirror bounces + optional flat sea mirror (P.527-6 ε); reflection 0.8 assumed; not compared with recordings; candidate for the windfarm far-range slope |
| D6 | Doppler-induced range bias ΔR = c·f_D/(2S) | **built, off** (2026-11-03) | `doppler`; 0.99 m at 10 m/s with **assumed** chirp 1.25 ms / B 967 MHz / up-sweep; adapter velocity untested in Gazebo |
| D7 | Phase z = √P·e^{jφ} | **built, off** | `phase` switch |
| D8 | Coherent interference \|Σz\|² | **built, off** | accumulation `coherent`; candidate for the 11–41 dB rotation-to-rotation flicker |
| D9 | Antenna response G(θ, φ) | **done** | `mas10_estimated` from Navtech CST plots; matches real azimuth response within ~1 dB (**measured**) |
| D10 | Weather attenuation | **built, off** (2026-11-03) | `weather`: ITU gas (P.676) + rain (P.838-3) + fog (P.840, matches itur); clutter attenuated too |
| D11 | Sensor PSF (range-only while beam sampling is on) | **done** | see C2 |
| D12 | Receiver noise I + N | **built, off** | `thermal` |
| D13 | Sea clutter I + C_sea | **built, off** | GIT σ⁰ + K-distribution; low priority |

**Deferred (Table 4):** full FMCW sample synthesis, raw ADC/IF output,
receiver electronics, full EM scattering, dynamic sea / ship–sea EM
interaction, data-driven generation. Revisit only if processed-level models
fail to reproduce something seen in MAS10 data or in perception results.
Why: post-return benchmark at N = 10 000 returns, 1.1 ms for direct
assignment vs 539–1612 ms for FMCW synthesis (**measured** by the user,
review Table 3).

## E. Validation (review §7.1–7.4, milestones M1–M3, M5)

| # | Objective | Status | Evidence / gap |
|---|---|---|---|
| E1 | (M2) Define the comparison procedure **before** comparative evaluation: measurement metrics (echo position error, range/azimuth extent, peak and integrated intensity, background statistics), perception metrics, acceptance criteria | **open** | metrics so far are ad hoc (peak dB above background, −3/−10/−20 dB widths, dB per range doubling). They need writing down with pass/fail thresholds |
| E2 | (M1) Design the physical experiment: targets, ranges, aspects, motion, crossings/occlusion, sea state, own-ship attitude, ground-truth sync, repeats | **open** | user's side |
| E3 | (M3) Collect the user's own MAS10 dataset with synchronised ground truth | **open** | meanwhile we use Navtech's public MAS10 recordings (4 files, AIS/GPS only) |
| E4 | (M5) Evaluate each extension against MAS10 data, one at a time | **partial** | done for the antenna, PSF and SURF shape; brightness (C1) still open |

## F. Perception evaluation (M6)

| # | Objective | Status | Evidence / gap |
|---|---|---|---|
| F1 | Run the same detector and tracker on real and simulated data; compare detection rate, false alarms, position error and track breaks / ID switches | **open** | no detector/tracker in this repo yet; the lab's `small_targets.py` attempt failed (1,600+ noise tracks) |

## G. Computational performance (M7)

| # | Objective | Status | Evidence / gap |
|---|---|---|---|
| G1 | Time each stage (ray–scene, return model, binning/PSF, output) | **partial** | lab: 0.08 s/rotation, 127k rays (targeted) vs 0.77 s, 1.78 M rays (55×81 grid) (**measured**, lab only). Gazebo timing line not yet reported |
| G2 | Measure memory use | **open** | |
| G3 | Run 20+ radars at once at the required rate | **open** | never tested; one rotation must take under 0.5 s per radar for real time |

## H. Final selection (M8)

| # | Objective | Status |
|---|---|---|
| H1 | Pick the configuration that passes E1's criteria and G3's rate with the least modelling detail, and record the evidence for each module kept or dropped | **open** |

---

## What this suggests about order (for discussion, not agreed)

1. Finish **C1** (brightness): every intensity metric depends on it.
2. Write down **E1** metrics and acceptance thresholds. The review says
   to do this before comparing configurations, and so far we haven't.
3. **G1/G3** multi-radar timing, because it can rule configurations out early.
4. Then extensions against data: D8 coherent (flicker), D4 attitude, D5
   multipath, D1 as an alternative to D2.
5. F1 needs a detector/tracker. Ask the user what they'll use.
