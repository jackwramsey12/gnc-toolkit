#include "gnc/control/actuator_limit.hpp"

#include <cmath>

namespace gnc::control {

std::optional<LimitResult> limit_actuator(double value, double lower, double upper)
{
    if (!std::isfinite(value) || !std::isfinite(lower) || !std::isfinite(upper)) {
        return std::nullopt;
    }

    if (lower > upper) {
        return std::nullopt;
    }

    if (value < lower) {
        return LimitResult{lower, LimitDirection::Lower};
    }

    if (value > upper) {
        return LimitResult{upper, LimitDirection::Upper};
    }

    return LimitResult{value, LimitDirection::None};
}

}  // namespace gnc::control
