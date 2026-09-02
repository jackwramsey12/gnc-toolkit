#include <cassert>
#include <cmath>
#include <limits>

#include "gnc/control/pid_controller.hpp"

int main()
{
    using gnc::control::LimitDirection;
    using gnc::control::PidController;

    const double kNaN = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();
    const double kTol = 1e-9;

    // 1. Proportional-only.
    {
        PidController pid(1.0, 0.0, 0.0, -100.0, 100.0);
        auto result = pid.update(2.0, 1.0);
        assert(result.has_value());
        assert(std::fabs(*result - 2.0) < kTol);
    }

    // 2. Integral accumulation.
    {
        PidController pid(0.0, 1.0, 0.0, -100.0, 100.0);
        pid.update(2.0, 1.0);
        auto result = pid.update(3.0, 1.0);
        assert(result.has_value());
        assert(std::fabs(*result - 5.0) < kTol);
        assert(std::fabs(pid.integral() - 5.0) < kTol);
    }

    // 3. Derivative-on-error.
    {
        PidController pid(0.0, 0.0, 1.0, -100.0, 100.0);
        pid.update(2.0, 1.0);
        auto result = pid.update(5.0, 1.0);
        assert(result.has_value());
        assert(std::fabs(*result - 3.0) < kTol);
    }

    // 4. First-call derivative kick (DD-8).
    {
        PidController pid(0.0, 0.0, 1.0, -100.0, 100.0);
        auto result = pid.update(4.0, 2.0);
        assert(result.has_value());
        assert(std::fabs(*result - 2.0) < kTol);
    }

    // 5. Anti-windup freezes integral while saturated.
    {
        PidController tight(0.0, 1.0, 0.0, -1.0, 1.0);
        double first_integral = 0.0;
        for (int i = 0; i < 3; ++i) {
            auto result = tight.update(10.0, 1.0);
            assert(result.has_value());
            assert(*result == 1.0);
            assert(tight.last_direction() == LimitDirection::Upper);
            if (i == 0) {
                first_integral = tight.integral();
            }
        }
        assert(std::fabs(tight.integral() - first_integral) < kTol);

        PidController wide(0.0, 1.0, 0.0, -1000.0, 1000.0);
        auto r1 = wide.update(10.0, 1.0);
        assert(r1.has_value());
        assert(std::fabs(wide.integral() - 10.0) < kTol);
        auto r2 = wide.update(10.0, 1.0);
        assert(r2.has_value());
        assert(std::fabs(wide.integral() - 20.0) < kTol);
        auto r3 = wide.update(10.0, 1.0);
        assert(r3.has_value());
        assert(std::fabs(wide.integral() - 30.0) < kTol);
    }

    // 6. Anti-windup does not freeze when error pulls back toward range.
    // See AMEND-1 in the decision log: redesigned as a 3-call sequence
    // (build integral without saturating, saturate and freeze, mild
    // pull-back that resumes accumulation) since the spec's original
    // 2-call numbers contradicted DD-3's own freeze condition.
    {
        PidController pid(0.0, 1.0, 0.0, -1.0, 1.0);

        auto r1 = pid.update(0.5, 1.0);
        assert(r1.has_value());
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::None);

        auto r2 = pid.update(10.0, 1.0);
        assert(r2.has_value());
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);

        auto r3 = pid.update(-0.3, 1.0);
        assert(r3.has_value());
        assert(std::fabs(pid.integral() - 0.2) < kTol);
        assert(pid.last_direction() == LimitDirection::None);
    }

    // 7. Non-positive dt.
    // Setup (two valid calls, same PidController(1.0, 0.0, 0.0, -1.0, 1.0)
    // gains/bounds as the spec's Testing Requirement #7) drives integral()
    // to a non-zero value and last_direction() to Upper before the
    // degenerate calls, so "state unchanged" is checked against genuine
    // accumulated state rather than trivially against the zero default.
    {
        PidController pid(1.0, 0.0, 0.0, -1.0, 1.0);
        pid.update(0.5, 1.0);   // unconstrained 0.5, within bounds: commits. integral() == 0.5.
        pid.update(2.0, 1.0);   // unconstrained 2.0, saturates Upper, error > 0: frozen.
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);

        auto r1 = pid.update(0.5, 0.0);
        assert(!r1.has_value());
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);

        auto r2 = pid.update(0.5, -1.0);
        assert(!r2.has_value());
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);
    }

    // 8. Non-finite error.
    // Same non-zero-state setup as Test 7.
    {
        PidController pid(1.0, 0.0, 0.0, -1.0, 1.0);
        pid.update(0.5, 1.0);
        pid.update(2.0, 1.0);
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);

        auto result = pid.update(kNaN, 1.0);
        assert(!result.has_value());
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);
    }

    // 9. Non-finite dt.
    // Same non-zero-state setup as Test 7.
    {
        PidController pid(1.0, 0.0, 0.0, -1.0, 1.0);
        pid.update(0.5, 1.0);
        pid.update(2.0, 1.0);
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);

        auto result = pid.update(0.5, kInf);
        assert(!result.has_value());
        assert(std::fabs(pid.integral() - 0.5) < kTol);
        assert(pid.last_direction() == LimitDirection::Upper);
    }

    // 10. Inverted bounds.
    // No non-zero-state setup here: with lower > upper, limit_actuator
    // rejects every call (see spec 1 DD-3), so this controller can never
    // successfully commit state in the first place -- the zero default is
    // the only reachable state to check "unchanged" against.
    {
        PidController pid(1.0, 0.0, 0.0, 1.0, -1.0);
        auto result = pid.update(0.5, 1.0);
        assert(!result.has_value());
        assert(pid.integral() == 0.0);
        assert(pid.last_direction() == LimitDirection::None);
    }

    // 11. reset().
    {
        PidController pid(0.0, 1.0, 0.0, -1.0, 1.0);
        pid.update(10.0, 1.0);
        pid.update(10.0, 1.0);
        pid.reset();
        assert(pid.integral() == 0.0);
        assert(pid.last_direction() == LimitDirection::None);

        auto result = pid.update(2.0, 1.0);

        PidController fresh(0.0, 1.0, 0.0, -1.0, 1.0);
        auto fresh_result = fresh.update(2.0, 1.0);

        assert(result.has_value());
        assert(fresh_result.has_value());
        assert(std::fabs(*result - *fresh_result) < kTol);
    }

    // 12. Default last_direction().
    {
        PidController pid(1.0, 0.0, 0.0, -1.0, 1.0);
        assert(pid.last_direction() == LimitDirection::None);
    }

    return 0;
}
