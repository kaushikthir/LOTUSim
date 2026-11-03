#include <algorithm>
#include <fmcw_radar/scattering/ConstantRcsScatter.hpp>

namespace fmcw_radar {

ConstantRcsScatter::ConstantRcsScatter(double rcsM2)
    : rcsM2_(std::max(0.0, rcsM2))
{
}

double ConstantRcsScatter::radarCrossSectionM2(const ScatterQuery& query) const
{
    (void)query;

    return rcsM2_;
}

}  // namespace fmcw_radar
