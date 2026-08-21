#include "gnc/frames/body_ned.hpp"

namespace gnc::frames {

BodyNedAttitude::BodyNedAttitude() : body_to_ned_(DCM::identity())
{
}

BodyNedAttitude::BodyNedAttitude(const DCM& body_to_ned) : body_to_ned_(body_to_ned)
{
}

BodyNedAttitude BodyNedAttitude::identity()
{
    return BodyNedAttitude();
}

gnc::math::Vector<3> BodyNedAttitude::to_ned(const gnc::math::Vector<3>& v_body) const
{
    return body_to_ned_.rotate(v_body);
}

gnc::math::Vector<3> BodyNedAttitude::to_body(const gnc::math::Vector<3>& v_ned) const
{
    return body_to_ned_.inverse().rotate(v_ned);
}

DCM BodyNedAttitude::dcm() const
{
    return body_to_ned_;
}

}  // namespace gnc::frames
