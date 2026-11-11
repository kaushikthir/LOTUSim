# Context

## Where things live

| What | Path |
|---|---|
| Package | `~/lotusim_ws/src/LOTUSim/systems/sensors/fmcw_radar_sensor/` |
| Radar library (no Gazebo) | `src/fmcw_radar/` |
| Gazebo adapter (scene → BVH, scheduling, ROS publish) | `src/fmcw_radar_sensor.cpp` |
| PPI display node | `src/fmcw_radar_marine_ppi.cpp` (2,700 lines, needs splitting) |
| Config (the one file every radar reads) | `src/fmcw_radar/configs/radar.json` — trailing comments name the file each key affects and its options |
| Config reference / history | `configs/README.md` (what each key does), `configs/CONFIG_NOTES.md` (versions, lab results) |
| Unit tests | `test/test_fmcw_radar.cpp` (49, all passing as of 2026-10-21) |
| Recording tools | `tools/` (colraw.py, ais.py, match_ais.py, point_response.py, fit_range_psf.py) |
| Offline lab (COLCON_IGNORE) | `~/lotusim_ws/radar_lab/` — `fmcw_radar/` is a **copy** of the src library (STATIC+PIC; synced 2026-11-03, identical except CMakeLists — re-sync with `rsync -a --delete --exclude=/CMakeLists.txt <src>/fmcw_radar/ radar_lab/fmcw_radar/` and update the lab source list), `lab_tests` / `lab_regression` targets run the src tests against it, `aspect_tool/`, `bench/radar_bench.cpp`, `tools/` (lab.py, gallery.py, windfarm.py, fog.py…), `results/` |
| MAS10 recordings | `~/lotusim_ws/coleraw_recordings/` |
| Lit review (current) | `~/Downloads/radar_lit_review_revised.tex` (2026-10-21; the user pasted this version on 2026-10-26). Latest PDF `Radar_Lit_Review_9-3.pdf` (2026-10-22). Older drafts: `radar_simulation_methodologies_corrected_full.tex` (2026-10-01) and many `radar_review_*.tex` |
| Technical report (LaTeX) | `~/lotusim_ws/radar_report/radar_report.tex` (no LaTeX installed locally) |
| Older full handoff | `~/lotusim_ws/RADAR_HANDOFF.md` (2026-10-20) |

Artifact pages (private): lab gallery https://claude.ai/artifact/HkM56vs6LNU1m3rdh6QbXL ·
logbook https://claude.ai/artifact/DZcu22ZGQCJviaTkcB1Byb ·
technical reference https://claude.ai/artifact/1iY4vDaAFTcbhTCuKAcUNd ·
radar equation map https://claude.ai/artifact/GnMCqYWqrxaLNwWkNXJKTm

## Lit review map (`radar_lit_review_revised.tex`)

| § | Content | Line |
|---|---|---|
| 2 | Problem statement: 20+ vessels each with a radar; output I(R,θ,t); MAS10 vs Simrad/Blighter (Table 1); Doppler/phase/multipath not required as *outputs* | 147 |
| 3 | Six modelling families; analytical + ray-based chosen | 376 |
| 4 | Focused review: Bridge Command, FERS, Li et al. (RCS lookup), RadaRays, Schüssler MIMO, ray metadata, Blender, Thieling digital twins, Hirsenkorn ray launching, SOARS, RadSimReal, Fourier Tracing. §4.4: Big-O (Table 2), post-return benchmark (Table 3: 1.1 / 47 / 539 / 1612 ms at N = 10k) | 521 |
| 5 | Research gap + research question | 3128 |
| 6 | Proposed solution: Table 4 baseline/incremental/deferred (4088), §6.2 V0 baseline (4282), Table 5 extensions (4567), extension equations (4705–5180) | 4027 |
| 7 | Future work: experiment design, data collection, 7-step evaluation, milestones M1–M8 (Table 6) | 5180 |
| App. | Effect coverage of reviewed architectures | 6261 |

Large commented-out blocks (old V0–V7 versions, SHENRON, ViRa, maritime
methods such as ASVSim and OpenMSL) are still in the file.

Key review claims the code relies on:
- Range-only PSF while beam sampling is on; 2D PSF only with one ray per azimuth.
- σ(ψ) aspect RCS and SURF η are **alternatives**, not combined.
- Doppler range bias estimate: B ≈ 0.97 GHz (if bin = resolution),
  T_chirp ≤ 1.25 ms → ~1 m at 10 m/s. Both assumptions unconfirmed.
- Baseline assumes a level radar; roll/pitch is an extension (our adapter
  already uses the full hull pose).

## Build and test

```bash
# user's build: always all four packages, or a stale .so is loaded
colcon build --packages-select lotusim_sensor_msgs lotusim_sensor_base fmcw_radar_sensor lotusim_sensor_plugin

# Claude's unit-test build (doesn't touch install/); run under bash, not zsh
bash -c 'source /opt/ros/jazzy/setup.bash && source ~/lotusim_ws/install/setup.bash && \
  cd ~/lotusim_ws/build/fmcw_radar_sensor && cmake . && \
  cmake --build . --target test_fmcw_radar fmcw_radar_sensor -j16 && \
  LD_LIBRARY_PATH=$PWD/src/fmcw_radar ./test_fmcw_radar'

# lab
cmake -S ~/lotusim_ws/radar_lab -B ~/lotusim_ws/radar_lab/build -DCMAKE_BUILD_TYPE=Release && cmake --build ~/lotusim_ws/radar_lab/build -j
cd ~/lotusim_ws/radar_lab && python3 tools/gallery.py [overview ships windfarm fog]
```

pip is blocked (PEP 668). numpy, scipy, matplotlib available; trimesh/pycollada not.

## Pipeline (current radar.json)

radar.json → ConfigLoader → ConfigValidation → ModelFactory → `FmcwRadar`.
Per sim step: adapter schedules due azimuths (400/rot, 2 Hz) → `scanAzimuths`:
targeted rays over each object's bounding sphere (0.1 m spacing, ≤10k/az)
→ `traceNearestBatch` (adapter, threads, sphere cull, BVH ≤8 tris/leaf,
Möller–Trumbore) → per hit `RadarReturnModel::calculate`
P = Pt·G·g·σ·Ae·g / (4πR²)² with σ from SurfScatter = R_eff[A + D cosⁿα]·R²·dΩ
→ `FmcwRangeProcessor` (floor(R/ΔR), measured PSF, power sum) → clutter, noise
(both off) → adapter `IntensityMapping` count = round((10log10 P + 192)/0.5)
→ one `RadarAzimuth` message per azimuth → PPI.
Radar frame: +X right, +Y up, −Z forward. Radar fixed to hull (no stabilisation).

Current settings: 76.5 GHz, 1000 m, 0.155 m cells, antenna `mas10_estimated`
(CST cuts, 1.9° × 15.7°), window ±2.7° × ±8°, grid 55×81, Pt 3.8e-4 W,
G 1047, SURF A 0.05 D 1 n 32 R_eff 1 (**uncalibrated**), psf
`mas10_measured`, noise/clutter off, db_offset −192, 0.5 dB/count.

## MAS10 facts (measured from recordings unless noted)

- 0.5 dB/count (noise spread 11.2 counts = 5.57 dB). Background exponential;
  rises 25–30 dB to 1 km in 2024–26 files (range gain); 2022 files flat
  (4 Hz, 0.175/0.115 m bins — maybe a different radar).
- Azimuth response −6/−7, −28/−29 dB at ±1/2 cells; range −3/−10/−20 dB
  widths 0.47/1.24/2.48 m (windfarm towers).
- Mount ~1.5 m (Hamble), ~4 m (windfarm = Rampion). Blank sector 162°–197°.
- Datasheet: EIRP 26 dBm; 25 m² reflector SNR 61/50/38.5 dB at 100/200/400 m
  (noise 5.2e-19 W is a least-squares fit to these).
- Harbour exit: use GPS COG (HDT ~40° off); radar azimuth offset 4.5°.
- Fog ship: support ship MMSI 235008177 (~28 m), seen from astern at 919 m,
  35–38 dB above background, swings 11–41 dB rotation to rotation.

## Where the recordings came from

`~/lotusim_ws/coleraw_recordings/` (18 GB) = Navtech's public **"Example
Marine datasets"** Confluence page:
https://navtechradar.atlassian.net/wiki/spaces/IA/pages/2402287656/Example+Marine+datasets
Folder names mirror its sections (open_sea, Harbors, Berthing,
inland_waterways, kayaks…, static_radar_installations); each has the .colraw
plus the page's screenshots/videos/GPS/AIS logs. Navtech's own PDF summary:
https://navtechradar.com/wp-content/uploads/2024/06/IA-Example-Radar-Data-140624-130846.pdf

Radar groups (read from each file's config record, 2026-10-26):

| Group | Files | Model field | Azimuths | Cell | Range | Rate | Median background 100 / 400 / 900 m |
|---|---|---|---|---|---|---|---|
| **MAS10 (use these)** | windfarm, hamble, exit-transit, fog (2024–26) | MAR292D1 | 400 | 0.1551 m | 1000–1200 m | 2 Hz | rises: e.g. 31→43→59, 65→83→92 counts |
| 2022 short-range | berthing ×3, river (CPR-converted, 2024) | blank | 400 | 0.175 m | 500 m | 4 Hz | flat/falling, low: ~12→9 |
| 2022 kayak | 2 kayak runs | blank | 400 | 0.115 m | 328 m | 4 Hz | ~15 |
| Coastal HDR | hdr331 shipping lane | blank | **800** | 0.23 m | 3000 m | 1 Hz | flat ~6 |

All share the Colossus format (uint8 per cell, encoder 0–5600); `range_gain`
= 1 and `range_offset` = 0 in every header (not informative). 0.5 dB/count
was only verified on the MAS10 group. Absolute count levels are NOT
comparable across groups.

**Not downloaded yet, worth getting:** "In development - Extended range CIR
dataset" (https://navtechradar.atlassian.net/wiki/spaces/IA/pages/2532966404)
— prototype radar at 1 km range, small sailboats and RIBs on a reservoir,
**plus a pedestrian carrying a large corner-cube reflector** → possible
known-RCS ground truth for ship-brightness calibration (todo #1). Check
it's a comparable radar/settings first.

## .colraw format

Record: uint32 len (LE) | uint32 type (LE) | 5 bytes | payload. Type 10 config,
type 255 raw-deflate (`zlib.decompress(x, -15)`). Colossus msg: 16-byte
signature, version, ID, BE uint32 length. ID 30 = FFT azimuth: sweep/encoder BE
uint16, seconds+ns **LE** uint32, uint8 per bin. Encoder 0–5600,
row = **floor**(enc·N/5600). `colraw.rotations(path, max_rotations, min_fill=0.85)`.

## Sources of the manufacturer numbers

| Value | Source | Saved copy |
|---|---|---|
| EIRP 26 dBm (0.39 W) | **Navtech email** | `reference/navtech_email.md` |
| SNR 61 / 50 / 38.5 dB at 100 / 200 / 400 m, 25 m² corner cube | **Navtech email** | `reference/navtech_email.md` |
| Noise varies 4 dB over −20…55 °C | **Navtech email** | `reference/navtech_email.md` |
| Gain 30.2 dBi (G = 1047), beam 1.9° × 15.7°, sidelobes −29.1 / −11.6 dB | **CST far-field plots** from Navtech | `reference/mas10_cst_*.png` |
| Frequency 76–77 GHz, 1 km range, 24 V / 24 W, 1.8° × 16° beam | public MAS10 datasheet | not saved |
| Pt = 3.8e-4 W (−4.2 dBm) | **derived**: EIRP / G, antenna losses assumed zero | — |
| Cell 0.1551 m, 400 azimuths, 2 Hz, 0.5 dB/count, PSF, background | **measured** from MAS10 `.colraw` recordings | `coleraw_recordings/` |

The user's own write-ups with a MAS10 parameter table and the Pt
calculation: `~/Downloads/experiment_setup_1.tex`,
`~/Downloads/experiment_setup(4).tex`. Code comments that say "datasheet"
for EIRP/SNR actually mean the Navtech email.

## Antenna: CST far-field plots (source of `mas10_estimated`)

Saved in `reference/` (provided by the user 2026-10-26): CST "Farfield
Directivity Abs", 76.5 GHz, main lobe 30.2 dBi at 0°.
- `mas10_cst_azimuth_phi0.png` — Phi=0 = **azimuth** (sideways) cut:
  3 dB width 1.9°, side lobe level −29.1 dB. Near-in sidelobes are spiky
  (about −2 to −30 dBi between 3° and 50°, peaks near +1 dBi at ±48°).
- `mas10_cst_elevation_phi90.png` — Phi=90 = **elevation** (up/down) cut:
  3 dB width 15.7°, side lobe level −11.6 dB; nulls ~±17°, ±37°, ±65°;
  sidelobe peaks ~18.5 dBi at ±25°, ~13.7 dBi at ±48°, ~6.5 dBi at ±82°.

Tables in `antenna/TabulatedAntennaPattern.cpp` = these plots read by eye,
in dB relative to the 30.2 dBi peak; main lobe filled with sinc² scaled to
the 3 dB widths. Elevation table matches the plot to ~1 dB at every
peak/null. Azimuth table uses the sidelobe **envelope** (−29 to −32 dB),
not the spikes. Only ±2.7° az × ±8° el is traced, so beyond-main-lobe
detail barely matters. Checked against recordings: azimuth response within
~1 dB of the windfarm towers. These are plots, not data files — if the
user can get the CST export (.txt/.csv), use it instead.

## SURF provenance (verified 2026-10-23)

Lit review §5.3.1 eqs. 47–48 ← RadaRays (Mock et al., IEEE RA-L 2025).
RadaRays code `radarays_ros/src/radarays_ros/radar_algorithms.cu`
`back_reflection_shader`: I = A + B·cos^C(θ), × ray energy. Their walls:
A 0.6, B 0.3, C 30 (grid-search tuned on Navtech data). Paper's printed
Eq. 5 has an extra term; code doesn't. Multiplying by R²·dΩ is our own step.

Checked 2026-10-26 (arXiv 2310.03505v2): the formula is a Phong-style
lighting model (paper cites Phong for C, the specular exponent; no Blinn).
Printed form: A + B·cos ω + S·cos^C ω. Fitted on a Navtech **CIR** indoor
corridor dataset by grid search on Mutual Information Score, which measures
image similarity, **not absolute brightness**. Table (v, A, S, C): wall 0.001/0.6/0.3/30,
wood 0.002/0.6/0.3/70, glass 0.05/0.01/0.04/1900, **metal 0/1.0/1.0/2000**
(metal is far more mirror-like than our n = 32). MulRan runs used hand-set values.

## External measurements that could help calibrate SURF (found 2026-10-26, not downloaded)

- Brooker, Lobsey & Hennessy 2008, "Radar cross sections of small boats at
  94 GHz": polar RCS vs aspect for several boats, up to a 41 ft cruiser;
  median RCS ~ linear in side-on area (non-metal boats). → whole-vessel
  brightness + aspect variation. https://www.semanticscholar.org/paper/a0bcd906eb7ffed4fa579df0e29785d7baf4e90c
- W-band multi-aspect HRRP (PMC8037360): 94 GHz FMCW range profiles of a
  ~30 ft dive boat and a 13 ft dinghy, binned in 5° aspect steps. → blob
  range shape vs aspect. https://pmc.ncbi.nlm.nih.gov/articles/PMC8037360
- Low-THz surface backscatter (PMC8122902): NRCS (normalised radar cross section) vs grazing angle at 79 GHz on
  surfaces of different roughness. → the mirror-vs-matte shape (A, n).
  https://www.ncbi.nlm.nih.gov/pmc/articles/PMC8122902/
- 77 GHz sea backscatter at low incidence (MDPI Remote Sens. 17(1):116) → clutter only.

## Simrad HALO20 (X-band reference radar, added 2026-11-11)

Navico "Halo20, 20+ and 24 Dome Radars Installation Manual" 988-12307-003 (2019), p. 27
(copy found at productimageserver.com/literature/installations/102852IN.pdf): X-band 9.4-9.5 GHz,
horizontal polarisation, solid state pulse compression, 10 W peak (20+: 25 W), pulse 0.04-64 us,
sweep bandwidth 48 MHz max, PRF 700-2400 Hz, min range 6 m, 24 NM (20+: 36 NM), beam 4.9 deg H x
25 deg V (-3 dB), sidelobes below -18 dB within +-10 deg / -23 dB outside, NF < 5 dB, 20-24 rpm
(20+: 20-60). Not stated: spoke count (2048 assumed, radar_pi), chirp shape, antenna gain.
Lab use: `radar_lab/tools/halo20_*.py`, results in `radar_lab/results/halo20_2026-11/`.
