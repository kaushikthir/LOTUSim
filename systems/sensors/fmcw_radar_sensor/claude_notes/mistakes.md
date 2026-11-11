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
