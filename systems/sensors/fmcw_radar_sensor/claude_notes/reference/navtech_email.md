# Navtech email (MAS10 test data)

Received by the user from Navtech (date and sender not recorded; pasted
into the chat 2026-10-26). Verbatim:

> SNR: we test each radar on a range targets at known distances, for a
> corner cube reflector of RCS 25m^2, the power on target is measured, then
> a measure of noise, from which SNR is calculated. For each target, SNR is
> as follows:
>     100m,     61 dB
>     200m,     50 dB
>     400m,     38.5 dB
>
> System noise temperature:
>     We run the radars in a thermal chamber and monitor the noise level
>     throughout its operating temperature range (-20 to 55°C)
>     We typically see a variation of 4 dB throughout this range.
>
> Power output:
>     EIRP,     26 dBm, 0.39W

## Used in the simulator for

| Value | Used for | Where |
|---|---|---|
| SNR 61 / 50 / 38.5 dB, 25 m² corner cube | least-squares fit of the noise level → `power_w` 5.2e-19 W (residuals +0.9 / −0.1 / −0.7 dB) | `radar.json` noise; test `Mas10Calibration.CornerReflectorSnrMatchesMeasurements` |
| 4 dB noise variation over −20…55 °C | `temperature_offset_db` range ±2 dB | `radar.json` noise |
| EIRP 26 dBm (0.39 W) | Pt = EIRP / G = 0.39 W / 1047 ≈ 3.8e-4 W | `radar.json` `transmit_power_w` |

Not stated in the email: how "power on target" and "noise" were measured
(bandwidth, processing, mount height, weather) → treat the noise fit as
± a few dB. Code comments call these "datasheet" values; they are from
this email.
