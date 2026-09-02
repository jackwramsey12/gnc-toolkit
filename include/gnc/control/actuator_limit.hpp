#pragma once

#include <optional>

namespace gnc::control {

// Which bound (if any) constrained the commanded value. See DD-2, DD-4.
enum class LimitDirection
{
    None,
    Lower,
    Upper
};

// output is value clamped to [lower, upper]; direction indicates which
// bound (if any) constrained it, using strict inequality (see DD-4):
// direction != None if and only if output != value. See DD-2.
struct LimitResult
{
    double output;
    LimitDirection direction;
};

// Clamps value to [lower, upper] and reports which bound (if any)
// constrained it.
//
// Returns std::nullopt (never a nonsensical result) if:
//   - lower > upper -- inverted bounds (see DD-3)
//   - value, lower, or upper is non-finite (NaN or Inf) (see DD-3)
//
// Otherwise, returns a LimitResult with:
//   output    = lower if value < lower
//             = upper if value > upper
//             = value otherwise
//   direction = LimitDirection::Lower if value < lower
//             = LimitDirection::Upper if value > upper
//             = LimitDirection::None  otherwise (including value == lower
//               or value == upper exactly; see DD-4)
std::optional<LimitResult> limit_actuator(double value, double lower, double upper);

}  // namespace gnc::control
