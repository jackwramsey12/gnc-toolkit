#include "gnc/frames/euler_conversions.hpp"

#include <algorithm>
#include <cmath>

#include "gnc/frames/quaternion_dcm.hpp"

namespace gnc::frames {

DCM euler_to_dcm(const EulerAngles& e)
{
    // Each axis below is a hardcoded unit vector, so from_axis_angle()'s
    // only failure case (axis.norm() < 1e-9) can never trigger -- see DD-2.
    DCM r_yaw = DCM::from_axis_angle(gnc::math::Vector<3>{0.0, 0.0, 1.0}, e.yaw()).value();
    DCM r_pitch = DCM::from_axis_angle(gnc::math::Vector<3>{0.0, 1.0, 0.0}, e.pitch()).value();
    DCM r_roll = DCM::from_axis_angle(gnc::math::Vector<3>{1.0, 0.0, 0.0}, e.roll()).value();

    return r_yaw.compose(r_pitch).compose(r_roll);
}

std::optional<EulerAngles> dcm_to_euler(const DCM& dcm)
{
    auto m = dcm.matrix();
    double m02 = std::clamp(m(0, 2), -1.0, 1.0);
    double pitch = -std::asin(m02);
    if (std::fabs(std::cos(pitch)) < 1e-9) {
        return std::nullopt;  // gimbal lock -- see DD-3.
    }

    double yaw = std::atan2(m(0, 1), m(0, 0));
    double roll = std::atan2(m(1, 2), m(2, 2));
    return EulerAngles(yaw, pitch, roll);
}

Quaternion euler_to_quaternion(const EulerAngles& e)
{
    return dcm_to_quaternion(euler_to_dcm(e));
}

std::optional<EulerAngles> quaternion_to_euler(const Quaternion& q)
{
    auto dcm = quaternion_to_dcm(q);
    if (!dcm.has_value()) {
        return std::nullopt;
    }

    return dcm_to_euler(dcm.value());
}

}  // namespace gnc::frames
