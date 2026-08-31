#include "gnc/frames/ecef_eci.hpp"

#include <cmath>

namespace gnc::frames {

EcefEciFrame::EcefEciFrame() : elapsed_s_(0.0), ecef_to_eci_(DCM::identity())
{
}

EcefEciFrame EcefEciFrame::identity()
{
    return EcefEciFrame();
}

EcefEciFrame::EcefEciFrame(double elapsed_s)
    : elapsed_s_(elapsed_s), ecef_to_eci_(DCM::identity())
{
    double theta = kEarthRotationRateRadPerSec * elapsed_s;
    double c = std::cos(theta);
    double s = std::sin(theta);

    gnc::math::Matrix<3, 3> m;
    // columns/rows form the standard passive Z-axis rotation -- see DD-1
    m(0, 0) = c;
    m(0, 1) = -s;
    m(0, 2) = 0.0;
    m(1, 0) = s;
    m(1, 1) = c;
    m(1, 2) = 0.0;
    m(2, 0) = 0.0;
    m(2, 1) = 0.0;
    m(2, 2) = 1.0;

    ecef_to_eci_ = DCM::from_matrix(m).value();
}

gnc::math::Vector<3> EcefEciFrame::rotate_to_eci(const gnc::math::Vector<3>& v_ecef) const
{
    return ecef_to_eci_.rotate(v_ecef);
}

gnc::math::Vector<3> EcefEciFrame::rotate_to_ecef(const gnc::math::Vector<3>& v_eci) const
{
    return ecef_to_eci_.inverse().rotate(v_eci);
}

DCM EcefEciFrame::dcm() const
{
    return ecef_to_eci_;
}

double EcefEciFrame::elapsed_seconds() const
{
    return elapsed_s_;
}

}  // namespace gnc::frames
