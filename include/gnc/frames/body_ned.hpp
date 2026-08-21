#pragma once

#include "gnc/frames/dcm.hpp"
#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Wraps a DCM representing the passive Body->NED local-tangent-plane
// attitude transform, per epic-05 EDD-3: to_ned() maps a vector's
// coordinates from the vehicle body frame into the local NED frame;
// to_body() maps the reverse direction. See DD-1.
class BodyNedAttitude
{
public:
    // Body frame aligned with NED (zero rotation).
    BodyNedAttitude();

    static BodyNedAttitude identity();

    // Wraps a DCM representing the passive Body->NED transform. Stored
    // as-is -- no additional validation, since DCM already guarantees
    // orthonormality (spec 2 DD-1). See DD-4.
    explicit BodyNedAttitude(const DCM& body_to_ned);

    // Body-frame vector -> NED-frame vector. See DD-1.
    gnc::math::Vector<3> to_ned(const gnc::math::Vector<3>& v_body) const;

    // NED-frame vector -> Body-frame vector, via dcm().inverse(). See DD-3.
    gnc::math::Vector<3> to_body(const gnc::math::Vector<3>& v_ned) const;

    // Underlying Body->NED DCM, for composing with later frame transforms
    // (spec 6/7) per EDD-2.
    DCM dcm() const;

private:
    DCM body_to_ned_;
};

}  // namespace gnc::frames
