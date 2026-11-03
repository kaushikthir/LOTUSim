# READ ME FIRST — Claude's restart file

You are Claude, picking up the LOTUSim MAS10 radar work after a reset.
Everything you need is in this folder. Read this file fully, then follow
"How to resume". Don't ask the user to re-explain what's written here.

## The mission

Build the simulator that answers the user's research question:

> Which radar-modelling components are necessary to generate MAS10-like
> range–azimuth intensity measurements that reproduce the behaviours
> relevant to maritime vessel detection and tracking, while remaining
> computationally practical for a multi-radar simulation (20+ radars)?

In practice: a modular ray-based simulator that outputs I(R, θ, t), one
timestamped azimuth at a time, starting from a first-hit baseline (V0).
Each extra effect is a switchable module, kept only if it brings the
output closer to real MAS10 data (blob shape, size, brightness vs range and
aspect) or improves detection/tracking, at a cost that 20+ radars can
afford. **The full objective list with status is in `objectives.md`.**

Source: the user's lit review *Radar Simulation Methodologies for Maritime
Vessel Perception* (current version `~/Downloads/radar_lit_review_revised.tex`,
2026-10-21; §6.2 = V0 baseline, Table 4 = baseline/incremental/deferred
effects, Table 5 = EXT-* extensions, §7 = milestones M1–M8), plus Navtech's
MAS10 data.

Every change must be **justified by measurement**: lab result or recording
comparison first, then the user's OK, then `src/`. Keep going from wherever
the notes leave off.

## The user

Kaushik, building this simulator for their project. Not an RF specialist.
- Plain words, short answers, explain every abbreviation. When confused, go
  **slowly: one idea per message**, with a concrete picture before any maths.
- They test in Gazebo themselves and report back with logs and screenshots.
- They want results shown before code goes in, and want to understand the
  code, not just have it work.
- They use bash; Claude's shell is zsh.

## Rules (non-negotiable)

1. **Never run LOTUSim/Gazebo or live tests.** Ask for logs/screenshots.
   The stack and models are buggy; don't blame code or models for a live
   failure without the user's context.
2. Offline lab (`~/lotusim_ws/radar_lab`) and unit tests: fine to run.
3. **Nothing goes into `src/` without showing results and getting an OK.**
4. A question or "what now" means **discuss, don't start**. Wait for "go".
5. Always say which numbers are **measured**, **from Navtech**, **derived**,
   or **estimated/guessed**.
6. Noise and sea clutter are low priority; the user doesn't want clutter.
7. Before deleting or overwriting anything, look at it and back it up.

## How to resume

1. Read, in order: `objectives.md` (what the software must achieve, and
   status), `todo.md` (what's next / waiting on the user),
   `progress.md` (top entry = latest state), `mistakes.md` (traps),
   `context.md` (paths, build/test, pipeline, MAS10 facts, sources).
2. Check reality matches the notes: the files exist, and the unit tests
   pass (command in `context.md` → "Build and test"; expect 49 passing).
   If something differs, say so before doing anything else.
3. Tell the user in 3–5 lines where things stand and what you propose next
   (from `todo.md`), then wait for "go".

## How to end a session (do this every time)

- Add a dated entry at the top of `progress.md`: what changed, what was
  measured (with numbers), what's untested.
- Update `todo.md`: done items out, new items in, "waiting on the user"
  current.
- Update the status column in `objectives.md` if anything moved.
- Add any new trap to `mistakes.md`.
- New facts, paths or sources go in `context.md`; new reference material
  (plots, emails, data) goes in `reference/` with a note on where it came from.

## Folder map

| File | What's in it |
|---|---|
| `README.md` | this file: mission, user, rules, how to resume and wrap up |
| `objectives.md` | development objectives from the lit review (output, baseline, calibration, extensions, validation, perception, performance), each with status |
| `todo.md` | open priorities, waiting-on-user items, refactoring ideas |
| `progress.md` | dated log, newest first |
| `mistakes.md` | traps already hit |
| `context.md` | where everything lives, build/test, pipeline, settings, MAS10 facts, sources, recordings, SURF provenance |
| `reference/navtech_email.md` | Navtech email: EIRP 26 dBm, SNR 61/50/38.5 dB, 4 dB temperature spread |
| `reference/mas10_cst_*.png` | Navtech CST antenna plots (azimuth Phi=0, elevation Phi=90) |

## State in one paragraph (as of 2026-10-26; check `progress.md` for newer)

`src/` runs: MAS10 antenna table (CST), targeted rays (0.1 m), EXT-SURF
scattering (A 0.05, D 1, n 32, R_eff 1 — **brightness not calibrated**),
measured MAS10 range PSF, noise and clutter off, 0.5 dB/count output.
49 unit tests pass. The user has **not yet tested this in Gazebo** after
the 2026-10-21 clean-up. Top priority after that test: **ship brightness
calibration** (sim ships estimated 10–30× too faint). Biggest gaps against
the lit review's plan: no written comparison metrics or acceptance criteria
(milestone M2), no detector/tracker for the perception evaluation, and no
multi-radar timing yet.

## Other places that hold history

- `~/lotusim_ws/RADAR_HANDOFF.md` — full handoff as of 2026-10-20.
- `src/fmcw_radar/configs/CONFIG_NOTES.md` — every config version and lab result.
- `src/fmcw_radar/configs/README.md` — what each `radar.json` key does.
- `~/lotusim_ws/radar_report/radar_report.tex` — technical report (LaTeX).
- Artifact pages (links in `context.md`): lab gallery, logbook, technical
  reference, radar equation map.
- Claude's own memory notes (`~/.claude/projects/-home-kaushik-lotusim-ws-src/memory/`)
  are a backup; this folder is the source of truth.
