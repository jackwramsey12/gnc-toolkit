#pragma once

#include <optional>

#include "gnc/frames/dcm.hpp"
#include "gnc/frames/quaternion.hpp"

namespace gnc::frames {

// Converts a Quaternion to the equivalent DCM, both representing the same
// passive frame-to-frame rotation (EDD-3). Normalizes q internally (spec 1
// Quaternion::normalized()); returns std::nullopt if q's magnitude is below
// 1e-9, the same threshold and failure case as Quaternion::normalized()
// itself. See DD-3.
std::optional<DCM> quaternion_to_dcm(const Quaternion& q);

// Converts a DCM to the equivalent Quaternion, both representing the same
// passive frame-to-frame rotation (EDD-3). Always succeeds -- every DCM is
// orthonormal by construction (spec 2 DD-1), so there is no degenerate
// input case (DD-4). Resolves the quaternion double-cover ambiguity by
// returning the representative with w() >= 0 (DD-5).
Quaternion dcm_to_quaternion(const DCM& dcm);

}  // namespace gnc::frames
