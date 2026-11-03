"""
Match AIS ships to MAS10 radar returns in a .colraw recording.

    python3 match_ais.py RECORDING.colraw GPS.log AIS.log OUTPUT_DIR \
        [--ais-start HH:MM:SS]

GPS log: NMEA GGA/GLL positions and HDT heading (own ship = radar).
AIS log: PuTTY capture of !AIVDM; it has no per-line time, so report
times come from the AIS "second" field, unwrapped forwards from the
log start (--ais-start, default read from the PuTTY header).

Per rotation inside the GPS time span, each AIS ship within the radar
range is placed at its range and bearing relative to the bow. The
offset between radar azimuth 0 and the bow is fitted (the offset that
puts most AIS ships on strong returns). Each ship's return is then
measured around that cell: peak above the range background, and the
azimuth and range extent at -3 dB and -10 dB.

Outputs: matches.csv, summary in stdout, overlay_*.png PPIs.
"""

import argparse
import csv
import datetime as dt
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ais  # noqa: E402
import colraw  # noqa: E402

EARTH_RADIUS_M = 6371000.0
DB_PER_COUNT = 0.5


def nmea_degrees(value, hemisphere):
    degrees = int(float(value) / 100)
    minutes = float(value) - 100 * degrees
    signed = degrees + minutes / 60.0
    return -signed if hemisphere in ("S", "W") else signed


def utc_seconds(day, hhmmss):
    hours, minutes, seconds = int(hhmmss[:2]), int(hhmmss[2:4]), float(hhmmss[4:])
    midnight = dt.datetime(day.year, day.month, day.day, tzinfo=dt.timezone.utc)
    return midnight.timestamp() + 3600 * hours + 60 * minutes + seconds


def read_gps(path, day, heading_source="cog"):
    """
    Arrays time, lat, lon, heading. heading_source "hdt" uses the
    logged HDT; "cog" (default) uses the course over ground from
    successive fixes. In the exit-a-harbour log HDT is ~40 deg off the
    GPS track (172 deg at 9.7 kn, confirmed by the satellite image and
    the radar's blanked sector), so it is not trusted by default.
    """
    times, lats, lons, headings = [], [], [], []
    heading = math.nan
    for line in open(path, errors="ignore"):
        fields = line.strip().split(",")
        if fields[0].endswith("HDT") and fields[1]:
            heading = float(fields[1])
        elif fields[0].endswith("GGA") and fields[2]:
            times.append(utc_seconds(day, fields[1]))
            lats.append(nmea_degrees(fields[2], fields[3]))
            lons.append(nmea_degrees(fields[4], fields[5]))
            headings.append(heading)
    times, lats, lons = np.array(times), np.array(lats), np.array(lons)
    if heading_source == "cog":
        east = np.radians(np.gradient(lons)) * EARTH_RADIUS_M * np.cos(np.radians(lats))
        north = np.radians(np.gradient(lats)) * EARTH_RADIUS_M
        cog = np.degrees(np.arctan2(east, north)) % 360.0
        # Smooth over ~5 s (the fixes are ~1 s apart).
        unwrapped = np.unwrap(np.radians(cog))
        kernel = np.ones(5) / 5.0
        smooth = np.convolve(np.pad(unwrapped, 2, mode="edge"), kernel, mode="valid")
        return times, lats, lons, np.degrees(smooth) % 360.0
    headings = np.array(headings)
    # Heading of a fix: the next HDT if none came before it.
    valid = ~np.isnan(headings)
    headings[~valid] = headings[valid][0]
    return times, lats, lons, headings


def ais_start_time(path, day, override):
    if override:
        return utc_seconds(day, override.replace(":", ""))
    header = open(path, errors="ignore").readline()
    match = re.search(r"(\d\d):(\d\d):(\d\d)", header)
    return utc_seconds(day, "".join(match.groups()))


def ais_times(positions, start):
    """Absolute time per report, unwrapping the 0..59 s field."""
    times = []
    minute = math.floor(start / 60.0) * 60.0
    last = start - 30.0
    for report in positions:
        if report.second >= 60:  # not available
            times.append(math.nan)
            continue
        t = minute + report.second
        while t < last - 30.0:
            t += 60.0
            minute += 60.0
        times.append(t)
        last = max(last, t)
    return np.array(times)


def local_xy(lat, lon, lat0, lon0):
    """East, north [m] of (lat, lon) from (lat0, lon0)."""
    east = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    north = math.radians(lat - lat0) * EARTH_RADIUS_M
    return east, north


def ship_positions(positions, times, t):
    """Latest report per MMSI within 90 s of t, dead-reckoned to t."""
    best = {}
    for report, report_time in zip(positions, times):
        if math.isnan(report_time) or abs(report_time - t) > 90.0:
            continue
        if report.lat > 90 or report.lon > 180:
            continue
        previous = best.get(report.mmsi)
        if previous is None or abs(report_time - t) < abs(previous[1] - t):
            best[report.mmsi] = (report, report_time)

    placed = {}
    for mmsi, (report, report_time) in best.items():
        speed = report.sog_kn * 0.514444 if report.sog_kn < 102.3 else 0.0
        course = math.radians(report.cog_deg if report.cog_deg < 360 else 0.0)
        elapsed = t - report_time
        north = speed * elapsed * math.cos(course)
        east = speed * elapsed * math.sin(course)
        lat = report.lat + math.degrees(north / EARTH_RADIUS_M)
        lon = report.lon + math.degrees(
            east / (EARTH_RADIUS_M * math.cos(math.radians(report.lat))))
        placed[mmsi] = (lat, lon, speed, abs(elapsed))
    return placed


def excess_db(image, filled):
    """dB above the per-range median background (0.5 dB per count)."""
    background = np.median(image[filled].astype(float), axis=0)
    return (image.astype(float) - background[None, :]) * DB_PER_COUNT


def measure(excess, filled, azimuth, rng_bin, azimuths, bins,
            search_az=3, search_bins=100):
    """Peak near (azimuth, bin) and its -3 / -10 dB extents."""
    rows = [(azimuth + d) % azimuths for d in range(-search_az, search_az + 1)]
    lo = max(0, rng_bin - search_bins)
    hi = min(bins, rng_bin + search_bins + 1)
    window = excess[rows, lo:hi].copy()
    window[~filled[rows], :] = -np.inf
    index = np.unravel_index(np.argmax(window), window.shape)
    peak_row = rows[index[0]]
    peak_bin = lo + index[1]
    peak = excess[peak_row, peak_bin]

    def extent(profile, centre, drop):
        left = centre
        while left > 0 and profile[left - 1] >= peak - drop:
            left -= 1
        right = centre
        while right < len(profile) - 1 and profile[right + 1] >= peak - drop:
            right += 1
        return right - left + 1

    # Azimuth profile: best of +-1 bin around the peak range, per azimuth.
    span = 12
    az_rows = [(peak_row + d) % azimuths for d in range(-span, span + 1)]
    az_profile = np.array([
        excess[r, max(0, peak_bin - 1): peak_bin + 2].max() if filled[r] else -np.inf
        for r in az_rows])
    range_profile = excess[peak_row, max(0, peak_bin - 80): peak_bin + 81]
    centre = peak_bin - max(0, peak_bin - 80)

    return {
        "peak_db": peak,
        "peak_azimuth": peak_row,
        "peak_bin": peak_bin,
        "az_cells_3db": extent(az_profile, span, 3.0),
        "az_cells_10db": extent(az_profile, span, 10.0),
        "range_bins_3db": extent(range_profile, centre, 3.0),
        "range_bins_10db": extent(range_profile, centre, 10.0),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("recording")
    parser.add_argument("gps")
    parser.add_argument("ais")
    parser.add_argument("output")
    parser.add_argument("--ais-start", default="")
    parser.add_argument("--max-rotations", type=int, default=400)
    parser.add_argument("--heading", choices=["cog", "hdt"], default="cog")
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)

    rotations = list(colraw.rotations(args.recording, max_rotations=args.max_rotations))
    configuration = rotations[0][0]
    azimuths = configuration.azimuth_samples
    bins = configuration.range_in_bins
    bin_m = configuration.bin_size_m
    max_range = bin_m * bins
    day = dt.datetime.fromtimestamp(rotations[0][1], dt.timezone.utc)

    gps_t, gps_lat, gps_lon, gps_heading = read_gps(args.gps, day, args.heading)
    positions, statics = ais.parse(open(args.ais, errors="ignore").readlines())
    report_times = ais_times(positions, ais_start_time(args.ais, day, args.ais_start))

    print(f"radar {len(rotations)} rotations "
          f"{dt.datetime.fromtimestamp(rotations[0][1], dt.timezone.utc):%H:%M:%S}-"
          f"{dt.datetime.fromtimestamp(rotations[-1][1], dt.timezone.utc):%H:%M:%S}, "
          f"GPS {dt.datetime.fromtimestamp(gps_t[0], dt.timezone.utc):%H:%M:%S}-"
          f"{dt.datetime.fromtimestamp(gps_t[-1], dt.timezone.utc):%H:%M:%S}, "
          f"AIS {len(positions)} reports, {len(statics)} static")

    # Candidate (rotation, ship, range, bearing relative to the bow).
    candidates = []
    for rotation_index, (_, t, image, filled) in enumerate(rotations):
        t_mid = t + 0.25
        if t_mid < gps_t[0] or t_mid > gps_t[-1]:
            continue
        lat0 = np.interp(t_mid, gps_t, gps_lat)
        lon0 = np.interp(t_mid, gps_t, gps_lon)
        heading = np.interp(t_mid, gps_t, np.unwrap(np.radians(gps_heading)))
        for mmsi, (lat, lon, speed, age) in ship_positions(positions, report_times, t_mid).items():
            east, north = local_xy(lat, lon, lat0, lon0)
            rng = math.hypot(east, north)
            if not (20.0 < rng < max_range - 20.0):
                continue
            true_bearing = math.atan2(east, north)
            relative = (true_bearing - heading) % (2 * math.pi)
            candidates.append((rotation_index, mmsi, rng, relative, speed, age))

    if not candidates:
        print("no AIS ships inside radar range during the GPS span")
        return

    # Fit the azimuth offset (radar azimuth 0 relative to the bow).
    excess_cache = {}

    def excess_of(index):
        if index not in excess_cache:
            _, _, image, filled = rotations[index]
            excess_cache[index] = excess_db(image, filled)
        return excess_cache[index]

    step = 2 * math.pi / azimuths
    scores = []
    for offset in range(azimuths):
        score = 0.0
        for rotation_index, _, rng, relative, _, _ in candidates:
            excess = excess_of(rotation_index)
            row = (int(round(relative / step)) - offset) % azimuths
            b = int(rng / bin_m)
            score += min(40.0, excess[[row, (row + 1) % azimuths, row - 1],
                                      max(0, b - 65): b + 66].max())
        scores.append(score)
    offset = int(np.argmax(scores))
    print(f"fitted azimuth offset: {offset} cells = {offset * 360.0 / azimuths:.1f} deg "
          f"(score {max(scores):.0f} vs median {np.median(scores):.0f})")

    rows = []
    for rotation_index, mmsi, rng, relative, speed, age in candidates:
        _, t, image, filled = rotations[rotation_index]
        row = (int(round(relative / step)) - offset) % azimuths
        result = measure(excess_of(rotation_index), filled, row, int(rng / bin_m),
                         azimuths, bins)
        static = statics.get(mmsi)
        rows.append({
            "rotation": rotation_index,
            "mmsi": mmsi,
            "name": static.name if static else "",
            "length_m": static.length_m if static else "",
            "beam_m": static.beam_m if static else "",
            "ais_range_m": round(rng, 1),
            "ais_bearing_deg": round(math.degrees(relative), 1),
            "speed_mps": round(speed, 1),
            "report_age_s": round(age, 1),
            "radar_range_m": round(result["peak_bin"] * bin_m, 1),
            "peak_db": round(result["peak_db"], 1),
            "az_width_3db_deg": result["az_cells_3db"] * 360.0 / azimuths,
            "az_width_10db_deg": result["az_cells_10db"] * 360.0 / azimuths,
            "range_3db_m": round(result["range_bins_3db"] * bin_m, 2),
            "range_10db_m": round(result["range_bins_10db"] * bin_m, 2),
        })

    with open(os.path.join(args.output, "matches.csv"), "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    # Per-ship summary (median over rotations).
    print("\nmmsi       name                 LxB      range_m  peak_dB  az3dB  az10dB  rng3dB_m  rng10dB_m  n")
    by_ship = {}
    for row in rows:
        by_ship.setdefault(row["mmsi"], []).append(row)
    for mmsi, ship_rows in sorted(by_ship.items(), key=lambda kv: np.median([r["ais_range_m"] for r in kv[1]])):
        med = lambda key: float(np.median([r[key] for r in ship_rows]))
        first = ship_rows[0]
        size = f"{first['length_m']}x{first['beam_m']}" if first["length_m"] != "" else "?"
        print(f"{mmsi}  {first['name'][:18]:18s}  {size:7s}  {med('ais_range_m'):7.0f}  "
              f"{med('peak_db'):6.1f}  {med('az_width_3db_deg'):5.1f}  {med('az_width_10db_deg'):6.1f}  "
              f"{med('range_3db_m'):8.2f}  {med('range_10db_m'):9.2f}  {len(ship_rows)}")

    # Overlay PPIs for a few rotations.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    used = sorted({c[0] for c in candidates})
    for rotation_index in used[:: max(1, len(used) // 3)][:3]:
        _, t, image, filled = rotations[rotation_index]
        size = 1000
        y, x = np.mgrid[0:size, 0:size]
        dx = (x + 0.5) / size * 2 - 1
        dy = (y + 0.5) / size * 2 - 1
        r = np.hypot(dx, dy)
        angle = np.mod(np.arctan2(dx, -dy), 2 * np.pi)
        a_index = ((angle / step).astype(int) - offset) % azimuths
        b_index = np.clip((r * max_range / bin_m).astype(int), 0, bins - 1)
        picture = image[a_index, b_index].astype(float)
        picture[r >= 1] = np.nan
        fig, axis = plt.subplots(figsize=(11, 11))
        axis.imshow(picture, cmap="viridis", vmin=np.percentile(image[filled], 5),
                    vmax=np.percentile(image[filled], 99.9),
                    extent=[-max_range, max_range, -max_range, max_range])
        for c in candidates:
            if c[0] != rotation_index:
                continue
            _, mmsi, rng, relative, _, _ = c
            px, py = rng * math.sin(relative), rng * math.cos(relative)
            axis.plot(px, py, "o", mfc="none", mec="red", ms=14, mew=1.5)
            static = statics.get(mmsi)
            axis.annotate(static.name if static and static.name else str(mmsi),
                          (px, py), color="red", fontsize=8, xytext=(8, 8),
                          textcoords="offset points")
        axis.set_title(f"rotation {rotation_index} "
                       f"{dt.datetime.fromtimestamp(t, dt.timezone.utc):%H:%M:%S} UTC, "
                       f"bow up, AIS in red (azimuth offset {offset * 360.0 / azimuths:.1f} deg)")
        fig.tight_layout()
        fig.savefig(os.path.join(args.output, f"overlay_{rotation_index:03d}.png"), dpi=80)
        plt.close(fig)


if __name__ == "__main__":
    main()
