# One azimuth of a rotating FMCW radar scan (MAS10-style AzimuthProfile).
#
# Published once per azimuth, in scan order. Successive messages form
# I(R, theta, t). Contains no ground truth (vessel IDs, true positions).

# stamp    = t_k, the simulation time at which this azimuth was measured
# frame_id = radar_id
std_msgs/Header header

string radar_id

# Rotation counter since the sensor started, and k in [0, azimuth_count)
uint32 rotation_index
uint32 azimuth_index
uint32 azimuth_count

# theta_k = 2 pi k / azimuth_count, clockwise from the platform bow [rad]
float32 azimuth_rad

float32 range_bin_m
uint32 range_bin_count
float32 rotation_rate_hz

# Intensity profile, one 8-bit count per range bin (range_bin_count
# entries), as the MAS10 reports it. Bin b covers
# [b * range_bin_m, (b + 1) * range_bin_m), and its power is
#
#     P [dBW] = intensity_db_offset + intensity_db_per_count * intensity[b]
#
# Count 0 means no return at or above intensity_db_offset.
uint8[] intensity
float32 intensity_db_per_count
float32 intensity_db_offset

# Mean receiver noise power per bin [dBW] (NaN when noise is disabled).
float32 noise_floor_db
