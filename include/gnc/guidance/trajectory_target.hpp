#pragma once

#include "gnc/math/linalg.hpp"

namespace gnc::guidance {

// A full 3D trajectory target: position and velocity in a local,
// frame-agnostic tangent frame where Z is "up" (altitude increases with
// positive Z) -- NOT gnc::frames' NED down-positive convention. See DD-2.
// Stores values exactly as given -- does NOT validate. See DD-3.
class TrajectoryTarget
{
public:
    // Origin, at rest: position (0,0,0), velocity (0,0,0).
    TrajectoryTarget();

    TrajectoryTarget(const gnc::math::Vector<3>& position,
                      const gnc::math::Vector<3>& velocity);

    // Vertical-only target: position (0, 0, altitude_m), velocity (0,0,0).
    // See DD-4.
    static TrajectoryTarget apogee(double altitude_m);

    gnc::math::Vector<3> position() const;
    gnc::math::Vector<3> velocity() const;

    // Convenience accessor: position().z(). See DD-2.
    double altitude() const;

private:
    gnc::math::Vector<3> position_;
    gnc::math::Vector<3> velocity_;
};

}  // namespace gnc::guidance
