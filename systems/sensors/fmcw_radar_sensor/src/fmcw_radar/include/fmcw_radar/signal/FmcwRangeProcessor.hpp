#pragma once

#include <complex>
#include <cstddef>
#include <vector>

#include "fmcw_radar/FmcwRadarConfig.hpp"
#include "fmcw_radar/FmcwRadarPrimitives.hpp"
#include "fmcw_radar/output/IMeasurementModel.hpp"

namespace fmcw_radar {

/*
 * Measurement formation with the optional extensions that act on the
 * range profile (lit review Sec. 5.3.5 and 5.3.8):
 *
 *   psf "hann", noncoherent   I = x * X, x = |H|^2       (EXT-PSF)
 *   psf "none", coherent      I_b = |sum_{i in b} z_i|^2 (EXT-COHERENT)
 *   psf "hann", coherent      I = |h * Z|^2              (both)
 *   psf "mas10_measured"      I = x * X, x = measured MAS10 range
 *                             response (noncoherent only)
 *
 * with z_i = sqrt(P_i) exp(-j 4 pi R_i / lambda) (EXT-PHASE). H is the
 * analytic DFT response of a periodic Hann window for a linear FMCW
 * beat tone (not hand-picked blur weights), energy-normalised so a
 * return's spread power sums to its own power.
 *
 * Plain V0 cells (psf "none", noncoherent) use DirectRangeMeasurement.
 */
class FmcwRangeProcessor final : public IMeasurementModel {
public:
    explicit FmcwRangeProcessor(const FmcwRadarConfig& config);

    void process(
        AzimuthProfile& profile,
        const std::vector<RangeContribution>& contributions) const override;

    double rangeBinSpacingM() const;

private:
    std::complex<double> dirichletResponse(double binOffset) const;

    std::complex<double> periodicHannResponse(double binOffset) const;

    // Owned copy: this object lives as long as the (movable) FmcwRadar.
    FmcwRadarConfig config_;

    std::size_t sampleCount_{0};
    std::size_t fftSize_{0};

    double rangeBinSpacingM_{0.0};
    double responseFloorLinearPower_{0.0};

    std::size_t maximumResponseHalfWidthBins_{0};

    bool coherent_{false};
    bool hannPsf_{false};

    // Measured PSF: power share at offsets -K..K, summing to 1.
    std::vector<double> measuredKernel_;
};

}  // namespace fmcw_radar
