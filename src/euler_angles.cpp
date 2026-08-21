#include "gnc/frames/euler_angles.hpp"

namespace gnc::frames {

EulerAngles::EulerAngles() : yaw_(0.0), pitch_(0.0), roll_(0.0)
{
}

EulerAngles::EulerAngles(double yaw_rad, double pitch_rad, double roll_rad)
    : yaw_(yaw_rad), pitch_(pitch_rad), roll_(roll_rad)
{
}

EulerAngles EulerAngles::zero()
{
    return EulerAngles();
}

double EulerAngles::yaw() const
{
    return yaw_;
}

double EulerAngles::pitch() const
{
    return pitch_;
}

double EulerAngles::roll() const
{
    return roll_;
}

}  // namespace gnc::frames
