#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::control {

// Linear state-feedback control law u = -Kx.
//
// K: InputDim x StateDim gain matrix
// x: StateDim state vector
//
// Returns std::nullopt if K or x contains a non-finite (NaN/Inf) element
// (see DD-3); otherwise always returns a present Vector<InputDim> equal to
// -K * x. Dimension compatibility between K and x is enforced at compile
// time via the InputDim/StateDim template parameters -- there is no
// runtime dimension-mismatch case (see DD-3).
template <int InputDim, int StateDim>
std::optional<gnc::math::Vector<InputDim>> control_law(
    const gnc::math::Matrix<InputDim, StateDim>& K,
    const gnc::math::Vector<StateDim>& x)
{
    if (!K.allFinite() || !x.allFinite()) {
        return std::nullopt;
    }

    return -K * x;
}

}  // namespace gnc::control
