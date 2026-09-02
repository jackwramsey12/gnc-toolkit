#include <cassert>
#include <limits>

#include "gnc/control/actuator_limit.hpp"

int main()
{
    using gnc::control::LimitDirection;
    using gnc::control::limit_actuator;

    const double kNaN = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();

    // 1. Unconstrained, within bounds.
    {
        auto result = limit_actuator(0.5, -1.0, 1.0);
        assert(result.has_value());
        assert(result->output == 0.5);
        assert(result->direction == LimitDirection::None);
    }

    // 2. Constrained above.
    {
        auto result = limit_actuator(2.0, -1.0, 1.0);
        assert(result.has_value());
        assert(result->output == 1.0);
        assert(result->direction == LimitDirection::Upper);
    }

    // 3. Constrained below.
    {
        auto result = limit_actuator(-2.0, -1.0, 1.0);
        assert(result.has_value());
        assert(result->output == -1.0);
        assert(result->direction == LimitDirection::Lower);
    }

    // 4. Exactly at upper bound -- confirms DD-4.
    {
        auto result = limit_actuator(1.0, -1.0, 1.0);
        assert(result.has_value());
        assert(result->output == 1.0);
        assert(result->direction == LimitDirection::None);
    }

    // 5. Exactly at lower bound -- confirms DD-4.
    {
        auto result = limit_actuator(-1.0, -1.0, 1.0);
        assert(result.has_value());
        assert(result->output == -1.0);
        assert(result->direction == LimitDirection::None);
    }

    // 6. Degenerate zero-width bounds (not inverted).
    {
        auto result = limit_actuator(5.0, 2.0, 2.0);
        assert(result.has_value());
        assert(result->output == 2.0);
        assert(result->direction == LimitDirection::Upper);
    }

    // 7. Inverted bounds.
    {
        assert(!limit_actuator(0.0, 1.0, -1.0).has_value());
    }

    // 8. Non-finite value.
    {
        assert(!limit_actuator(kNaN, -1.0, 1.0).has_value());
        assert(!limit_actuator(kInf, -1.0, 1.0).has_value());
    }

    // 9. Non-finite lower bound.
    {
        assert(!limit_actuator(0.5, kNaN, 1.0).has_value());
    }

    // 10. Non-finite upper bound.
    {
        assert(!limit_actuator(0.5, -1.0, kInf).has_value());
    }

    return 0;
}
