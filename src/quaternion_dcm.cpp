#include "gnc/frames/quaternion_dcm.hpp"

#include <Eigen/Geometry>

namespace gnc::frames {

std::optional<DCM> quaternion_to_dcm(const Quaternion& q)
{
    auto qn = q.normalized();
    if (!qn.has_value()) {
        return std::nullopt;
    }

    Eigen::Quaterniond eq(qn->w(), qn->x(), qn->y(), qn->z());
    // eq.toRotationMatrix() is the active rotation matrix for qn; DCM's
    // convention is passive (EDD-3), i.e. the transpose -- mirrors spec 2
    // DD-2's from_axis_angle() transpose step.
    gnc::math::Matrix<3, 3> passive = eq.toRotationMatrix().transpose();

    return DCM::from_matrix(passive);
}

Quaternion dcm_to_quaternion(const DCM& dcm)
{
    // dcm.matrix() is the passive matrix; transpose back to the active
    // convention Eigen's matrix-to-quaternion constructor expects (inverse
    // of the transpose step above).
    gnc::math::Matrix<3, 3> active = dcm.matrix().transpose();

    Eigen::Quaterniond eq(active);
    eq.normalize();

    if (eq.w() < 0.0) {
        eq.coeffs() *= -1.0;
    }

    return Quaternion(eq.w(), eq.x(), eq.y(), eq.z());
}

}  // namespace gnc::frames
