#include "gnc/frames/quaternion.hpp"

namespace gnc::frames {

Quaternion::Quaternion() : q_(1.0, 0.0, 0.0, 0.0)
{
}

Quaternion::Quaternion(double w, double x, double y, double z) : q_(w, x, y, z)
{
}

Quaternion::Quaternion(const Eigen::Quaterniond& q) : q_(q)
{
}

Quaternion Quaternion::identity()
{
    return Quaternion();
}

double Quaternion::w() const
{
    return q_.w();
}

double Quaternion::x() const
{
    return q_.x();
}

double Quaternion::y() const
{
    return q_.y();
}

double Quaternion::z() const
{
    return q_.z();
}

std::optional<Quaternion> Quaternion::normalized() const
{
    if (q_.norm() < 1e-9) {
        return std::nullopt;
    }

    return Quaternion(q_.normalized());
}

Quaternion Quaternion::conjugate() const
{
    return Quaternion(q_.conjugate());
}

Quaternion Quaternion::compose(const Quaternion& other) const
{
    return Quaternion(q_ * other.q_);
}

gnc::math::Vector<3> Quaternion::rotate(const gnc::math::Vector<3>& v) const
{
    return q_.conjugate() * v;
}

}  // namespace gnc::frames
