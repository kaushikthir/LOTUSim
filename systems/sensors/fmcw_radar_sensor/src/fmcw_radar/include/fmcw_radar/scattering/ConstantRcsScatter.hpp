#pragma once

#include "fmcw_radar/scattering/IScatterModel.hpp"

namespace fmcw_radar {

/*
 * Spec V0 baseline: every hitting ray carries the same target-level RCS,
 * weighted by its normalised beam-sample weight.
 *
 * Note: a target that only partly fills the sampled beam returns
 * RCS x (fraction of the sampling window it covers), so small targets
 * fall off as R^-6 rather than R^-4. Prefer "surf".
 */
class ConstantRcsScatter final : public IScatterModel {
public:
    explicit ConstantRcsScatter(double rcsM2);

    double radarCrossSectionM2(const ScatterQuery& query) const override;

private:
    double rcsM2_;
};

}  // namespace fmcw_radar
