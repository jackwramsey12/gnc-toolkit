#include "gnc/frames/ned_ecef.hpp"

#include <cmath>

namespace gnc::frames {

NedEcefFrame::NedEcefFrame(const GeodeticPosition& reference)
    : reference_(reference),
      origin_(geodetic_to_ecef(reference)),
      ned_to_ecef_(DCM::identity())
{
    double lat = reference.latitude();
    double lon = reference.longitude();
    double sin_lat = std::sin(lat);
    double cos_lat = std::cos(lat);
    double sin_lon = std::sin(lon);
    double cos_lon = std::cos(lon);

    gnc::math::Matrix<3, 3> m;
    // columns = North, East, Down expressed in ECEF -- see DD-5
    m.col(0) = gnc::math::Vector<3>(-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat);
    m.col(1) = gnc::math::Vector<3>(-sin_lon, cos_lon, 0.0);
    m.col(2) = gnc::math::Vector<3>(-cos_lat * cos_lon, -cos_lat * sin_lon, -sin_lat);

    ned_to_ecef_ = DCM::from_matrix(m).value();
}

gnc::math::Vector<3> NedEcefFrame::rotate_to_ecef(const gnc::math::Vector<3>& v_ned) const
{
    return ned_to_ecef_.rotate(v_ned);
}

gnc::math::Vector<3> NedEcefFrame::rotate_to_ned(const gnc::math::Vector<3>& v_ecef) const
{
    return ned_to_ecef_.inverse().rotate(v_ecef);
}

gnc::math::Vector<3> NedEcefFrame::position_to_ecef(const gnc::math::Vector<3>& p_ned) const
{
    return origin_ + ned_to_ecef_.rotate(p_ned);
}

gnc::math::Vector<3> NedEcefFrame::position_to_ned(const gnc::math::Vector<3>& p_ecef) const
{
    return ned_to_ecef_.inverse().rotate(p_ecef - origin_);
}

DCM NedEcefFrame::dcm() const
{
    return ned_to_ecef_;
}

gnc::math::Vector<3> NedEcefFrame::origin() const
{
    return origin_;
}

GeodeticPosition NedEcefFrame::reference() const
{
    return reference_;
}

}  // namespace gnc::frames
