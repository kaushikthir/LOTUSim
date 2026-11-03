# Progress (newest first)

## 2026-11-03 (end) — one overview of the day

- `radar_lab/results/OVERVIEW_2026-11.md`: extensions, lab sync, PPI table,
  scorecard + blind spots, canonical test, proposed tests 2-5, open decisions.

## 2026-11-03 (late night) — canonical-shape test (sim only, MATLAB reference)

- MATLAB R2026a available (Radar, Phased Array, Antenna, RF toolboxes licensed).
  `rcssphere/rcsdisc/rcscylinder` match textbook formulas to 0.1 %.
- radar_lab: `scenes/canonical/*.stl`, `aspect_tool/canonical_rcs`,
  `tools/canonical.py` -> results/canonical_2026-11/ (README has the table).
- **Finding:** SURF's RCS is capped at ~area (incoherent, area-proportional);
  flat faces/corners return 4 pi A^2/lambda^2. SURF today is 9 dB low on a
  sphere, 52 dB low on a face-on disc, 37 dB on a cylinder, 54-56 dB on corner
  reflectors (with multipath). Best single SURF fit still 15 dB RMS. Likely main
  cause of "ships 20-30 dB too faint". Options: physical-optics facet term, or
  aspect RCS from MATLAB PO (test 2, not started).
- Correction: the lab's trihedral is square-faced: 12 pi a^4/lambda^2 =
  153,000 m^2 (51.9 dBsm) for 0.5 m, not the 17,000 m^2 (triangular) quoted earlier.

## 2026-11-03 (night) — PPI pictures and accuracy scorecard (lab)

- Bench now passes per-target name, bow, position, speed (`"name"`, `"speed_mps"`);
  old scenes unchanged (checked). `tools/extensions_ppi.py` -> results/extensions_2026-11/ppi/.
- Bench trihedral opens towards its stern quarter: use aspect 135 to face the radar.
- SURF (R_eff 1) is tens of dB too faint for corner reflectors (0.5 m trihedral
  ideal 42 dBsm).
- `tools/evaluate.py` -> results/accuracy_2026-11/: 11 combinations scored vs
  windfarm towers, fog ship, point response, runtime. SURF is the big step (tower
  RMS 29 -> 12 dB, slope -16 -> -10); calm-sea multipath best addition (RMS 9.0,
  +11 dB at 900 m); ship still 23 dB too faint in every combination; coherent
  6x slower. Details in summary.md there.

## 2026-11-03 (evening) — lab synced with src

- Lab copy differed from pre-extension src only by the code src deleted on
  10-21 (surface_gamma, sinc, DebugRecorder, RCS comment). Backed up to
  `radar_lab/backups/2026-11-03_before_src_sync/` (library tgz, old bench
  binary, old build dir, 17 configs), then mirrored src into the lab.
- 17 lab configs used `surface_gamma` (incl. lab.py's ant_psf_spec32): converted
  to the identical SURF form (A 0, D 1, n = exponent, R_eff = gamma).
- Bench check: 6 configs x 4 targets (commando, box, cylinder, trihedral),
  power and counts **identical** to the old lab build.
- New lab targets `lab_tests` (71 pass) and `lab_regression` (hashes = src
  baseline). Release-build multipath cost: +29 % (2), +30 % (3), +146 % (2 + sea).

## 2026-11-03 (later) — extensions finished

- 2 aspect tests were the tests' fault / a real flaw: (1) MAS10 antenna table
  drops ~0.1 dB within 0.07 deg, so the absolute check now uses a constant
  antenna (within 0.2 %); (2) psi per ray varied over the hull -> psi now from
  the vessel origin (`SurfaceHit::modelPosition`).
- c475e17 EXT-ASPECT complete (adapter bow = model +X, assumption, + position).
- `~/lotusim_ws/radar_lab/aspect_tool/` builds against the **src** library
  (needs `-Wl,--disable-new-dtags`, else the installed .so loads and segfaults).
  Commando table saved in `radar_lab/results/extensions_2026-11/`.
- dc21e56 EXT-MPATH: `path/MultipathTracer`; sea eps 9.50 - j18.39 computed from
  ITU-R P.527-6 eqs. 14-27 (PDF text read locally); SURF bistatic half vector.
  An old SURF test passed a zero return direction -> zero now means monostatic.
- Final: 71 unit tests + regression pass; adapter compiles; nothing run in Gazebo.

## 2026-11-03 — RADAR_EXTENSIONS_TASK_1 (paused at ~95% context)

Task file: user's `RADAR_EXTENSIONS_TASK_1.md` (build EXT-WEATHER, DOPPLER,
ASPECT, MPATH in **src**, all off by default, commit after each).
Branch `radar-extensions` in `~/lotusim_ws/src/LOTUSim` (main untouched).

- c332067 snapshot of all previously uncommitted work (incl. claude_notes).
- 5912c24 `test/test_regression.cpp` + `test/BoxScene.hpp`: FNV hash of every
  bin, 6 configs; baseline `test/data/regression_baseline.txt` recorded from
  the unchanged library. Starting point was **49** tests (handoff said 50; stale).
- 8ced08d **EXT-WEATHER done**: `propagation/AtmosphericPropagation`, gas +
  P.838-3 rain + P.840 fog (K_l 2.896 @15 C, 2.486 @25 C — matches itur values
  from the task; itur itself not installed). Clutter gets same loss. 5 tests.
- 3ff1193 **EXT-DOPPLER done**: `signal/DopplerRangeBias`, `SurfaceHit::velocity`,
  `RangeContribution::rangeOffsetM` (bin only). Adapter fills velocity from
  WorldLinear/AngularVelocity of the model's velocity link minus the radar's
  (**untested in Gazebo**). 0.989 m @10 m/s. 4 tests.
- 45cd8b3 **EXT-ASPECT WIP**: `scattering/AspectRcsScatter`, `isPerTarget()`,
  per-object weight normalisation in `fmcw_radar.cpp`, `SurfaceHit::modelForward`,
  config/loader/validation/radar.json. **2 tests fail** (not investigated):
  `AspectRcs.VesselPowerIndependentOfRayCount`, `AspectRcs.PowerFollowsTheTable`.
- Regression hashes unchanged after every step; adapter compiles.
- Build/test helper used: see context.md build command, plus
  `./test_fmcw_radar_regression` (same LD_LIBRARY_PATH).

## 2026-10-26 (later) — objectives from the lit review

- User pasted the current lit review (= `~/Downloads/radar_lit_review_revised.tex`,
  2026-10-21; the paste was cut off, so the rest was read from the file).
- Wrote `objectives.md`: 8 groups (A output, B baseline, C calibration,
  D extensions, E validation, F perception, G performance, H selection),
  each checked against the code. Done: output contract, baseline, antenna,
  PSF. Built but off: phase, coherent, noise, clutter. Open: aspect RCS,
  multipath, Doppler bias, weather, written metrics (M2), detector/tracker,
  multi-radar timing.
- Updated README (mission = research question; section refs now §6.2 /
  Tables 4–5), context.md (review path + section map), todo.md (objective IDs,
  new proposals). No code changed; 49 tests still pass.

## 2026-10-26 — notes folder, sources, recordings survey

- Created `claude_notes/` + workspace-root `CLAUDE.md` pointer.
- Saved Navtech CST antenna plots (`reference/mas10_cst_*.png`); checked the
  antenna tables against them (elevation within ~1 dB at every peak/null;
  azimuth uses the sidelobe envelope).
- Saved the Navtech email (EIRP, SNR, temperature) as
  `reference/navtech_email.md`; added a "sources" table to context.md.
- Found the recordings' origin (Navtech "Example Marine datasets") and read
  every file's config: only 4 files are MAS10 (MAR292D1); others are three
  different set-ups with incomparable count levels (table in context.md).
  Spotted a Navtech dataset with a corner-cube reflector (not downloaded).
- Explained dB / dBi / dBW / dBm, gain (unitless, 30.2 dBi = 1047), EIRP,
  and that Pt is derived, not given. User found dB concepts confusing:
  go slowly, one idea per message.

## 2026-10-23 — understanding the code, SURF source check

- Walked the user through the library (scan loop, `calculate`, BVH, SURF,
  dΩ, G vs g, ConfigLoader, scattering factory toggle, SeaGeometry).
- Verified SURF against RadaRays source code (see context.md). Their C = 30
  supports our n = 32; their A = 0.6 suggests our A = 0.05 may be low.
- Published "MAS10 Radar Equation Map" artifact
  (https://claude.ai/artifact/GnMCqYWqrxaLNwWkNXJKTm), incl. the RadaRays check.
- Created `claude_notes/` (this folder) and a workspace-root `CLAUDE.md` pointer.

## 2026-10-21 — dead code removed, config tidied (in src, user OK'd)

- Deleted: `SurfaceGammaScatter`, `SincAntennaPattern`, `DebugRecorder`
  (+ `ScanDebug*` arg on scan/scanAzimuths, `RaySample`/`ScanDebug` structs),
  `mas10.json` (+ its test + CONFIG_NOTES section), ~180-line RCS reference
  comment in `ConstantRcsScatter.cpp`, `tools/__pycache__`.
- Tests that used surface_gamma now use SURF with A 0, D 1, n 0 (identical
  maths), renamed `SurfAreaDensity.*`. **49 tests pass**, clean build.
- `radar.json`: trailing comments `// [options]  file it affects`, header
  lists refused combinations. New `configs/README.md` explains every key.
  Values verified unchanged. `.vscode/settings.json` maps
  `**/fmcw_radar/configs/*.json` to jsonc (no red squiggles).
- LaTeX report `~/lotusim_ws/radar_report/radar_report.tex` restructured:
  core equation chain + value/source tables in main body, reference in annexes.
- User has NOT yet rebuilt/tested in Gazebo after these changes.

## 2026-10-20 — port of SURF + targeted rays to src (awaiting Gazebo test)

- src = lab library: EXT-SURF (`surf`), targeted sampling, adapter
  `targetBounds()`. Lab evidence: targeted 0.1 m vs 15.5 M-ray grid
  0.2/0.2/2.9 dB at 100/400/800 m, 127k rays & 0.08 s/rotation vs 1.78 M &
  0.77 s for 55×81 grid. Range law: constant_rcs −17/−18, SURF −11/−12 dB per
  doubling (physics −12, real ships −9 to −11).
- Gallery commando peaks 100/200/400/800 m: V0 38/21/5/−12, old 30/12/−4/−18,
  lab 33/22/10/−2 dB above noise.
- Fog ship ≈ 1000 m² effective RCS; 28 m stand-in gives 1–20 m² → sim ships
  likely 10–30× too faint (**estimate**; rests on fitted noise level).
- Windfarm towers: sim too bright close, too dim far (lab 18 dB vs real 48 at
  879 m); real slope −5.8 dB/doubling. **Unexplained.**
- Small-target tracker (`small_targets.py`) failed (1,600+ noise tracks).

Earlier history: `~/lotusim_ws/RADAR_HANDOFF.md` and `configs/CONFIG_NOTES.md`.
