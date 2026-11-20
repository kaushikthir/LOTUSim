# Mistakes and traps (don't repeat)

## Working with the user
- Ran LOTUSim/Gazebo myself and wasted the user's time (2026-10-19). Never do it.
- Started work when the user only asked a question. Discuss first, wait for "go".
- Over-simplified the LaTeX report when asked to reorganise it; the user
  wanted the same technical standard, just better organised. Ask what level
  they want before rewriting.
- Gave explanations that were too abstract (dΩ as "solid angle in sr").
  Lead with a concrete picture, then the maths.

## Build / environment
- Test binary and lab bench load the **installed** `libfmcw_radar.so` unless
  `LD_LIBRARY_PATH` points at the build dir → ABI crash. Lab library is STATIC.
- User's colcon build must include all four packages, or a stale .so loads.
- Claude's shell is zsh: sourcing ROS setup from a package dir fails; wrap in
  `bash -c '...'`. Use quoted heredocs (`<<'EOF'`) for Python with backticks.
- No LaTeX installed: .tex files can't be compiled locally — say so.

## Recordings
- Encoder → row uses **floor**, not round (rounding merged azimuths).
- FFT timestamps are **little-endian**; other Colossus fields big-endian.
- Harbour AIS offset first fitted as 324.9° from HDT — wrong. Use GPS COG.

## Lab
- Bench `heading_deg` is a compass heading. Use `lab.facing(bearing, aspect)`
  (aspect 0 = bow at radar) or each target shows a different side; this
  confounded the first range-law numbers.

## Config
- `radar.json` keys missing or misspelt fall back silently to struct
  defaults for optional keys — check the start-up log for the values used.
- VS Code flags `//` comments in radar.json unless associated with jsonc
  (done in `.vscode/settings.json`). The loader accepts comments
  (`ignore_comments=true`), including end-of-line ones.

## MATLAB / long runs (2026-11-11)
- MATLAB started from Claude's shell dies when VS Code/Claude restarts (even setsid): use
  `systemd-run --user --collect`, checkpoint chunks, one job per unit with MemoryMax.
- Never leave a big job unattended without testing the real settings: rcs with 360 angles per call
  needed 17-28 GB and both runs were OOM-killed within 5 min; the finisher then ran anyway.
  Use 10 angles per call for 2M+ triangle ships; log exit codes.
- MATLAB rcs opens a waitbar window per call that steals focus: run
  `env -u DISPLAY -u WAYLAND_DISPLAY matlab -nodisplay -batch ...`.
- MATLAB remesh MaxEdgeLength alone -> ~1 mm triangles -> NaN; always set MinEdgeLength.
- LOTUSim .stl next to a .dae may be a placeholder cube; read model.sdf for the mesh actually used.

## 2026-11-16: MATLAB rcs PO is wrong with triangles larger than about lambda/2
- I had blamed the faceted-sphere W-band error on "facets acting as mirrors". That was wrong. An exact
  PO (phase integrated over each triangle, radar_lab/results/rcs_viz_2026-11/po.py) gives pi r^2
  within 0.6 dB on the same spheres.
- MATLAB on a smooth 5 cm sphere at 76.5 GHz (diag/edge_test.m), median error vs solver triangle size:
  2 lambda +11.5 dB, 1 lambda +1.6, lambda/2 +0.6, lambda/4 +0.1.
- "Large flat triangles OK" was tested only at the plate peak, where every triangle is in phase, so
  that test could not show the error.
- So every MATLAB ship table is inflated: triangles were about 3 lambda at X and 8-24 lambda at W.
  Exact PO is 6-52 dB lower. The earlier "MATLAB matches the ONERA FREMM measurement" was a coincidence.
- Exact single-bounce PO without the sea is far below real ships (bare DTMB median -11 dBsm at X), so
  table values also need hull-sea and corner double bounces. The remaining far-field queue
  (rcsff-matlab, plan_all.txt) uses the same coarse triangles; its results will be inflated too.
