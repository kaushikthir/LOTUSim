#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/antenna/IAntennaPattern.hpp"
#include "fmcw_radar/clutter/IClutterModel.hpp"

namespace fmcw_radar {

/*
 * Statistical sea clutter (EXT-CLUTTER, lit review Sec. 5.3.9).
 *
 * No sea surface is traced. For each range bin at range R:
 *
 * 1. Geometry (flat sea, radar h above it)
 *        grazing angle    psi = asin(h / R)
 *        patch area       A   = R * theta_az * dR / cos(psi)
 *    The patch lies at elevation -psi; it is only lit if that is inside
 *    the sampled vertical beam, and then gets antenna gain g(0, -psi).
 *
 * 2. Mean reflectivity sigma0(psi, sea state, polarisation, wind
 *    direction) from the GIT model (Horst, Dyer & Tuley 1978), in the
 *    form given in Appendix A of Gregers-Hansen & Mital, NRL/MR/5310--
 *    12-9346 (2012), with its sea state -> wind speed -> average wave
 *    height relations. GIT is stated for 1-100 GHz and 0.1-10 deg
 *    grazing; W-band data behind it are sparse.
 *
 * 3. Mean clutter power, the radar equation with sigma = sigma0 * A:
 *        Pc = Pt G^2 g^2 lambda^2 sigma0 A / ((4 pi)^3 R^4)
 *
 * 4. Fluctuation, compound K (or Rayleigh):
 *        C = Pc * tau * s
 *    s   speckle, exponential with mean 1, new every scan and bin;
 *    tau texture, gamma with shape nu and mean 1, a smooth random field
 *        on the sea surface (correlation length texture_cell_m) that
 *        drifts downwind; it is the same field for every azimuth, so
 *        patches look the same from neighbouring beams.
 *    The texture is a Gaussian field (hashed nodes on a square grid,
 *    smooth weights renormalised to unit variance) mapped through the
 *    gamma quantile function, so its distribution is exactly gamma.
 *
 * Bins whose mean clutter is 30 dB or more under the lowest 8-bit
 * output level are skipped (they cannot show); this only saves time.
 *
 * Not modelled: shadowing of the sea behind ships, earth curvature,
 * platform tilt, Doppler. The output is a pure function of the seed,
 * time, azimuth and geometry (spec REP-1).
 */
class SeaClutter final : public IClutterModel {
public:
    SeaClutter(const FmcwRadarConfig& config, const IAntennaPattern& antenna);

    void apply(AzimuthProfile& profile, const ClutterContext& context)
        const override;

    /*
     * GIT mean reflectivity [dB] for the configured frequency,
     * polarisation and sea state, before sigma0_offset_db.
     * relativeWindRad: look direction minus the wind-from direction.
     */
    double sigma0Db(double grazingRad, double relativeWindRad) const;

    /*
     * Mean clutter power [W] in the bin centred at rangeM, for a radar
     * radarHeightM above the sea; 0 where the sea is not lit.
     */
    double meanPowerW(
        double rangeM,
        double radarHeightM,
        double relativeWindRad) const;

private:
    // Per-bin quantities that depend only on range and radar height.
    void prepareForHeight(double radarHeightM, std::size_t binCount) const;

    double nodeGaussian(std::int64_t ix, std::int64_t iy) const;

    double textureFromGaussian(double gaussian) const;

    // A copy: the radar that owns this model may be moved.
    FmcwRadarConfig config_;

    // Owned by the radar on the heap, so it stays put when the radar moves.
    const IAntennaPattern& antenna_;

    double wavelengthM_;
    // EXT-WEATHER one-way attenuation [dB/km]; 0 when off.
    double weatherDbPerKm_;
    double averageWaveHeightM_;
    double windSpeedMps_;
    double floorW_;

    // Gamma quantile on a uniform grid of Gaussian values g in [-6, 6].
    std::vector<double> textureQuantile_;

    // Cached per bin for preparedHeightM_ (scans are single-threaded).
    mutable double preparedHeightM_{-1.0};
    mutable std::vector<double> binMeanNoWindW_;
    mutable std::vector<double> binWindExponent_;
};

}  // namespace fmcw_radar
