#pragma once

#include "gnc/frames/dcm.hpp"
#include "gnc/frames/geodetic.hpp"
#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Local NED (North-East-Down) tangent-plane frame anchored at a WGS84
// geodetic reference point, and its relationship to ECEF. Wraps the
// passive NED->ECEF DCM (DD-5) plus the reference point's ECEF origin.
// See DD-4 for the free-vector-rotation vs. absolute-position method
// split.
class NedEcefFrame
{
public:
    // No default constructor -- see DD-6.
    explicit NedEcefFrame(const GeodeticPosition& reference);

    // Free-vector rotation only (velocity, acceleration, any relative
    // displacement) -- no translation. See DD-4.
    gnc::math::Vector<3> rotate_to_ecef(
        const gnc::math::Vector<3>& v_ned) const;
    gnc::math::Vector<3> rotate_to_ned(
        const gnc::math::Vector<3>& v_ecef) const;

    // Absolute position conversion: rotation + translation via the
    // reference point's ECEF origin. See DD-4.
    gnc::math::Vector<3> position_to_ecef(
        const gnc::math::Vector<3>& p_ned) const;
    gnc::math::Vector<3> position_to_ned(
        const gnc::math::Vector<3>& p_ecef) const;

    // Underlying NED->ECEF DCM, for composing with spec 7's ECEF->ECI DCM
    // per EDD-2.
    DCM dcm() const;

    // Reference point's ECEF Cartesian origin: geodetic_to_ecef(reference()).
    gnc::math::Vector<3> origin() const;

    // Reference geodetic point as given to the constructor.
    GeodeticPosition reference() const;

private:
    GeodeticPosition reference_;
    gnc::math::Vector<3> origin_;
    DCM ned_to_ecef_;
};

}  // namespace gnc::frames
