#pragma once

#include <optional>

#include "gnc/frames/dcm.hpp"
#include "gnc/frames/euler_angles.hpp"
#include "gnc/frames/quaternion.hpp"

namespace gnc::frames {

// Converts EulerAngles to the equivalent passive DCM by composing three
// single-axis DCM::from_axis_angle() rotations (Z, then Y, then X). Always
// succeeds -- see DD-2.
DCM euler_to_dcm(const EulerAngles& e);

// Converts a DCM to the equivalent EulerAngles via closed-form asin/atan2
// extraction. Returns std::nullopt at gimbal lock (pitch = +-90 deg,
// detected as |cos(pitch)| < 1e-9) -- see DD-3.
std::optional<EulerAngles> dcm_to_euler(const DCM& dcm);

// Converts EulerAngles to the equivalent Quaternion by chaining
// euler_to_dcm() then dcm_to_quaternion(). Always succeeds -- see DD-4.
Quaternion euler_to_quaternion(const EulerAngles& e);

// Converts a Quaternion to the equivalent EulerAngles by chaining
// quaternion_to_dcm() then dcm_to_euler(). Returns std::nullopt if q's
// magnitude is below 1e-9 (Quaternion::normalized()'s threshold) or if the
// resulting attitude is at gimbal lock -- see DD-4. The two causes are not
// distinguishable from the return value alone.
std::optional<EulerAngles> quaternion_to_euler(const Quaternion& q);

}  // namespace gnc::frames
