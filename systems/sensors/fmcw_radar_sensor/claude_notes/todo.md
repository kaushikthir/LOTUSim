# To do

## From 2026-11-12 (lab findings) — noted, not acted on

- **Sea does not block rays** (bench and, per bench comment, LOTUSim): with multipath off,
  rays that go below the horizon pass through the sea and hit underwater hull/land.
  Found because flipping DTMB upright changed nothing (same hits, same power).
  Effect: ships slightly too big/bright, SURF counts underwater hull. Lab fix: in
  BenchScene::traceNearest drop hits beyond the ray's sea-intersection distance. User: later.
- **Coherent + aspect_rcs overcounts**: RCS table already is a coherent sum; re-summing its
  even slices coherently gave ships +0.2..+8.5 dB total, +2..+16 dB peak (PHA worst).
  Land (SURF) fine (-0.8 dB). ppi_realistic ships too bright. Fix: ships non-coherent, land
  coherent; src: refuse/warn aspect_rcs + coherent. (tools/coherent_compare.py)
- HALO20 sidelobes are published: -18 dB within +-10 deg, -23 dB outside (one-way, Navico IM
  988-12307-006 p.22). Lab blur uses assumed -25/-30. Option: halo20Estimated antenna table.
- DTMB: lab now uses radar_lab/assets/dtmb_upright.stl (tools/make_dtmb_upright.py);
  LOTUSim asset still upside down (user: not now).
- Readability rename: halo20_coast.py done (outputs bit-identical); halo20_look, halo20_ppi,
  mas10_coast still to do.

## From 2026-11-11 (MATLAB RCS, HALO20 lab) — proposed, not agreed

- Check the finished X-band tables (DTMB/FREMM/PHA) and the auto-rebuilt HALO20 pictures.
- Resolve MATLAB vs Python PO (3-16 dB) on known shapes (plate, sphere, corners, NASA almond
  9.92 GHz EMCC) before any 77 GHz tables (MATLAB can't mesh 77 GHz ships).
- User: fix LOTUSim models (commando/pha bow -X, FREMM axis + no collision, DTMB upside down,
  pha no visual, waterline) — asset changes in src, need OK.
- Decide target radar for "realistic": MAS10, HALO20 or both; define metrics (objective E1);
  MOANA dataset (HALO4 X-band + RAS6 W-band, same scenes) as reference.
- Optional src: tapered (Gaussian) beam option for non-MAS10 antennas; X-band weather values.
- Optional: ONERA match runs at 15 deg (ship2/ship3, ~35 min each), queued then paused.

## Next from the canonical-shape test (proposed, not agreed)

- Test 2: MATLAB physical-optics RCS of a vessel mesh (try a small object first;
  77 GHz may need too fine a mesh). Would give aspect tables independent of SURF.
- Decide how to fix flat-surface brightness: PO facet term vs aspect tables.
- Also proposed: test 3 FMCW signal chain vs MATLAB, test 4 flicker vs Swerling,
  test 5 multi-radar cost. Full list: radar_lab/results/OVERVIEW_2026-11.md.

## Extensions task (branch `radar-extensions`) — done 2026-11-03

All four built, off by default, 71 tests + regression pass. Open:
- User: Gazebo test with everything off (expect the same picture as before),
  then each switch alone. Rebuild all four packages first.
- User: confirm Gazebo models face +X (bow) for aspect_rcs; check the start-up
  log shows the `weather=off / doppler=off / multipath=off` lines.
- Decide whether to merge `radar-extensions` into main.
- Ask Navtech: chirp duration, bandwidth, sweep direction, polarisation.
- Calibrate: aspect tables and SURF against real ships (still todo #1).

## Waiting on the user

- Gazebo test of the current src (SURF + targeted rays, after the 2026-10-21
  dead-code removal; rebuild all four packages first). Ask for:
  - start-up `configuration "..."` log line,
  - the `rotation … total=` timing line,
  - PPI screenshots of commandos at 100 / 200 / 400 / 600 m, plus a 1000 m display.
- Git: should `claude_notes/` be committed or `.gitignore`d? Last commit is
  "whatever man" with many uncommitted changes — suggest committing a known-good state.
- Who added the PPI "PALETTE MULTI" control? (unknown)

- Review `objectives.md` (written 2026-10-26 from the lit review): are the
  statuses right, and do you agree with the suggested order at the bottom?
- Which detector/tracker will be used for the perception evaluation (objective F1)?
- Is collecting your own MAS10 dataset (M1/M3) still planned, and when?

## Agreed priorities

(IDs in brackets refer to `objectives.md`.)

1. **Ship brightness calibration [C1].** Fit `surf_reflectance` (and maybe A) so
   the 28 m fog ship gives ~35–37 dB at ~930 m from astern. Prefer a
   box-built workboat stand-in over scaled commando. Check vs harbour ships.
   Best ground truth: MAS10 recording of a corner reflector (ask user/tech lead).
   Candidate: Navtech "Extended range CIR dataset" has a pedestrian with a
   large corner-cube reflector (see context.md → recordings); not downloaded yet.
   Possible reference: aspect RCS curves (Brooker et al., 94 GHz small boats).
2. **Noise [D12, C3]:** built (`thermal`, 5.2e-19 W); turn on, check the PPI copes.
3. **Rotation-to-rotation flicker** (real 11–41 dB): try coherent summing
   [D8] and/or own-boat roll/pitch [D4].
4. Later: background gain vs range [C3], multipath [D5], multi-bounce
   corners, detailed meshes [D3], shore collision.

## Proposed from the lit review (not agreed yet)

- **[E1] Write the comparison metrics and pass/fail thresholds down**
  before comparing more configurations (review §7.4 step 1, M2).
- **[G1/G3] Multi-radar timing**: time each stage; try N radars in the lab
  bench before Gazebo.
- **[B2]** Quantify the error from using the sim-step pose instead of the
  pose interpolated to t_k.
- **[D1]** Aspect-dependent RCS as an alternative to SURF (needs 76.5 GHz RCS data).
- **[D6]** Doppler range bias: ask Navtech for the chirp bandwidth/duration first.

## Refactoring candidates (discussed, not started)

- Merge `DirectRangeMeasurement` + `RangeBinner` into `FmcwRangeProcessor`.
- Pull BVH/tracer out of the adapter into its own class; point the lab at the
  src library instead of a copy.
- Targeted sampling bypasses `IBeamSampler` (free function in scan loop).
- Split/trim the 2,700-line PPI (bitmap font, fake sea texture, panels).
- Config: make all keys required / warn on unknown keys; struct defaults
  differ from radar.json (mode grid vs targeted, db_offset −200 vs −192,
  psf none); noise power default duplicated in ModelFactory.cpp.
- Leftover blank lines in `fmcw_radar.cpp` scan loop where `recordRay` was.
