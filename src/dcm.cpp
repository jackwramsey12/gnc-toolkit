#include "gnc/frames/dcm.hpp"

#include <cmath>

#include <Eigen/Geometry>

namespace gnc::frames {

DCM::DCM() : m_(gnc::math::Matrix<3, 3>::Identity())
{
}

DCM::DCM(const gnc::math::Matrix<3, 3>& m) : m_(m)
{
}

DCM DCM::identity()
{
    return DCM();
}

std::optional<DCM> DCM::from_matrix(const gnc::math::Matrix<3, 3>& m)
{
    DCM candidate(m);
    if (!candidate.is_orthonormal(1e-9)) {
        return std::nullopt;
    }

    return candidate;
}

std::optional<DCM> DCM::from_axis_angle(const gnc::math::Vector<3>& axis, double angle_rad)
{
    if (axis.norm() < 1e-9) {
        return std::nullopt;
    }

    gnc::math::Vector<3> unit_axis = axis.normalized();
    Eigen::AngleAxisd aa(angle_rad, unit_axis);
    return DCM(aa.toRotationMatrix().transpose());
}

bool DCM::is_orthonormal(double tol) const
{
    auto residual = m_.transpose() * m_ - gnc::math::Matrix<3, 3>::Identity();
    return residual.norm() <= tol && std::fabs(m_.determinant() - 1.0) <= tol;
}

DCM DCM::compose(const DCM& other) const
{
    return DCM(other.m_ * m_);
}

gnc::math::Vector<3> DCM::rotate(const gnc::math::Vector<3>& v) const
{
    return m_ * v;
}

DCM DCM::inverse() const
{
    return DCM(m_.transpose());
}

gnc::math::Matrix<3, 3> DCM::matrix() const
{
    return m_;
}

}  // namespace gnc::frames
