# Progress (newest first)

## 2026-11-11 — MATLAB ship RCS, X-band aspect tables, HALO20 lab pictures (offline, lab only)

Nothing in src changed. Folders under `radar_lab/results/`.
- `xband_ship_check_matlab_2026-11/` (MATLAB R2026a `rcs(platform, Solver="PO")`, 9.41 GHz HH, 0.5 deg):
  plate vs exact formula within 0.3 dB at edge lambda (passed). Medians [MATLAB]:
  commando 8 m 14.0 dBsm (VV 14.2), commando x5.6 = 45 m 34.7, FREMM x0.72 = 103 m 36.9.
  vs Williams table: +4, +6, -0.1 dB. vs ONERA airborne (15 deg look-down) 48 m 41 / 105 m 50 dBsm:
  equal to our mean / 13 dB above our median. MATLAB - Python PO = +3 to +16 dB, unexplained.
  Traps found: default remesh makes ~1 mm triangles -> NaN (fix MinEdgeLength = edge/4);
  UseFileAsMesh biased -3 / -9.5 dB; error depends on triangles per face, not edge/lambda
  (2 m plate at 3 lambda: -0.28 dB).
- `xband_rcs_tables_2026-11/`: X-band aspect_rcs tables for the 5 LOTUSim vessels, el 0.5 and 3 deg,
  json in the sim's format (0-180 deg from model +X, mean over +-2 deg both sides). Finished so far:
  WAM-V median 1.8 dBsm (Herselman RIBs 1-5 m2), commando 13.9; DTMB, FREMM, PHA running (ETA 18:30).
- LOTUSim model problems found (not fixed, src): commando/pha bow at -X; FREMM long axis Y and no
  collision; DTMB mesh z-down (keel up in Gazebo, gz-common confirms); pha = commando.dae x10, no
  visual; .stl files beside commando/fremm are placeholders; waterline = model z 0 (commando keel at 0).
  Fixed DAE reader (`dae_reader.py`: polylist, cm units).
- HALO20 [Navico manual 988-12307-003 p.27]: 9.4-9.5 GHz, H pol, 10 W, 48 MHz sweep (3.12 m cells,
  derived), 4.9 x 25 deg beam, sidelobes < -18 / -23 dB, NF < 5 dB, 20-24 rpm.
  Lab: `tools/halo20_ppi.py` (config), `tools/halo20_look.py` (soft beam by azimuth convolution,
  coherent speckle with 2.4 deg sub-beam, receiver noise after the beam), `tools/halo20_coast.py`
  (invented coast: hills, cliff, breakwater, buildings, island; land = SURF in a separate run;
  `coast/scene_3d.html` three.js viewer). With MATLAB tables WAM-V/commando are ~20 dB brighter
  than SURF. Pictures look radar-like; land brightness uncalibrated; sidelobe shape assumed.
- MAS10 version: `tools/mas10_coast.py` (lab radar.json = src, coast scaled x0.4 to fit 1 km, noise
  5.2e-19 W added after). SURF ships faint as known; DTMB invisible (upside-down mesh); variant with
  X-band tables x(76.5/9.41)^2 (+18 dB, ROUGH stand-in, flat-panel scaling) makes ships clear.
  All picture scripts rerun automatically when the X-band table queue ends (unit xtab-halo20).
- W-band tables: MATLAB at 76.5 GHz NOT trustworthy on these meshes (2 m plate 14 dB low at any mesh;
  faceted sphere 21-31 dB high: facets act as mirrors at 3.9 mm). So `results/wband_rcs_tables_2026-11/
  convert_tables.py`: X-band table x (76.5/9.41)^n, n = 0.5 default (Skolnik sqrt(f), +4.6 dB, extrapolated
  past ~9 GHz), n = 2 upper bound (+18.2 dB). mas10_coast.py variants 3 (sqrt f) and 4 (f^2).
  DTMB upright bare hull X-band median 41.1 dBsm (Skolnik for ~8.4 kt [assumed] ~51 dBsm: no superstructure).

## 2026-11-11 — X-band ship RCS ballpark (Cowork session, offline, lab only)

- `radar_lab/results/xband_ship_check_2026-11/`: own physical-optics (PO) solver
  `po.py` (exact triangle integral, two-sided facets, embree shadowing, perfect
  metal, single bounce). Checked: square plate = textbook exactly; MATLAB disc
  within 0.3 dB except deep nulls.
- 9.41 GHz, 0.5 deg grazing, 0-360 deg in 0.1 deg. Medians vs published
  (Williams 1978 table / Skolnik formula):
  commando 8 m 10.6 dBsm (table 9 m fishing vessel 5-10 dBsm, on the edge);
  commando x5.6 = 45 m 22.8 (small coaster 13-29, inside);
  FREMM x0.72 = 103 m 20.6 (frigate 37-50, 16+ dB low);
  FREMM 142 m 24.7 (Skolnik 6.7 kt 49 dBsm, about 25 dB low).
- Likely why FREMM is low: stealth-shaped hull vs 1970s frigates in the table,
  and PO has no deck/superstructure corner bounces. Not separated yet.
- Found: `pha` mesh is a byte copy of commando.dae; `fremm` model.sdf has NO
  collision, so the radar adapter cannot see it in Gazebo.
- Checks the method on LOTUSim meshes, not the radar simulator. Not run in src.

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

## 2026-11-16: Ship RCS Explorer
- https://claude.ai/artifact/UuiLraUXXU6cetsf3FUSpr: polar RCS around a top-down view of each ship plus
  a rotatable 3D heat map, X and W bands. Built by radar_lab/results/rcs_viz_2026-11/make_viz_data.py
  with po.py (exact coherent PO, z-buffer shadowing).
- Finding: in a typical 5 deg sector the brightest 1% of triangles carry 80-97% of the echo. The
  even spread of aspect_rcs over all hits is not realistic.
