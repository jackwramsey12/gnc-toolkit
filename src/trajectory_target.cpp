#include "gnc/guidance/trajectory_target.hpp"

namespace gnc::guidance {

TrajectoryTarget::TrajectoryTarget()
    : position_(gnc::math::Vector<3>::Zero()), velocity_(gnc::math::Vector<3>::Zero())
{
}

TrajectoryTarget::TrajectoryTarget(const gnc::math::Vector<3>& position,
                                    const gnc::math::Vector<3>& velocity)
    : position_(position), velocity_(velocity)
{
}

TrajectoryTarget TrajectoryTarget::apogee(double altitude_m)
{
    return TrajectoryTarget(gnc::math::Vector<3>(0.0, 0.0, altitude_m),
                             gnc::math::Vector<3>::Zero());
}

gnc::math::Vector<3> TrajectoryTarget::position() const
{
    return position_;
}

gnc::math::Vector<3> TrajectoryTarget::velocity() const
{
    return velocity_;
}

double TrajectoryTarget::altitude() const
{
    return position_.z();
}

}  // namespace gnc::guidance
