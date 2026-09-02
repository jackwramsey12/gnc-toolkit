#include <cassert>
#include <cmath>
#include <limits>
#include <optional>

#include "gnc/guidance/apogee_predictor.hpp"

namespace {

constexpr double kLengthTol = 1e-6;

bool nearly_equal(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
    using gnc::guidance::predict_apogee;
    using gnc::math::Vector;

    const double kNaN = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();

    auto constant_deceleration = [](double g) {
        return [g](const Vector<3>&, const Vector<3>&) { return g; };
    };

    // 1. Closed-form match, clean numbers.
    {
        auto result = predict_apogee(Vector<3>(0.0, 0.0, 100.0),
                                      Vector<3>(0.0, 0.0, 20.0),
                                      constant_deceleration(10.0));
        assert(result.has_value());
        assert(*result == 120.0);
    }

    // 2. Closed-form match, realistic gravity.
    {
        constexpr double kG = 9.80665;
        constexpr double kV = 60.0;
        auto result = predict_apogee(Vector<3>(0.0, 0.0, 0.0),
                                      Vector<3>(0.0, 0.0, kV),
                                      constant_deceleration(kG));
        assert(result.has_value());
        assert(nearly_equal(*result, kV * kV / (2.0 * kG), kLengthTol));
    }

    // 3. Not ascending, zero velocity.
    {
        auto result = predict_apogee(Vector<3>(0.0, 0.0, 100.0),
                                      Vector<3>(0.0, 0.0, 0.0),
                                      constant_deceleration(9.80665));
        assert(!result.has_value());
    }

    // 4. Not ascending, descending.
    {
        auto result = predict_apogee(Vector<3>(0.0, 0.0, 100.0),
                                      Vector<3>(0.0, 0.0, -5.0),
                                      constant_deceleration(9.80665));
        assert(!result.has_value());
    }

    // 5. Non-finite position.
    {
        assert(!predict_apogee(Vector<3>(0.0, 0.0, kNaN),
                                Vector<3>(0.0, 0.0, 20.0),
                                constant_deceleration(9.80665))
                    .has_value());
        assert(!predict_apogee(Vector<3>(0.0, 0.0, kInf),
                                Vector<3>(0.0, 0.0, 20.0),
                                constant_deceleration(9.80665))
                    .has_value());
    }

    // 6. Non-finite velocity.
    {
        assert(!predict_apogee(Vector<3>(0.0, 0.0, 100.0),
                                Vector<3>(0.0, 0.0, kNaN),
                                constant_deceleration(9.80665))
                    .has_value());
        assert(!predict_apogee(Vector<3>(0.0, 0.0, 100.0),
                                Vector<3>(0.0, 0.0, kInf),
                                constant_deceleration(9.80665))
                    .has_value());
    }

    // 7. Non-positive deceleration.
    {
        const Vector<3> position(0.0, 0.0, 100.0);
        const Vector<3> velocity(0.0, 0.0, 20.0);
        assert(!predict_apogee(position, velocity, constant_deceleration(0.0)).has_value());
        assert(!predict_apogee(position, velocity, constant_deceleration(-1.0)).has_value());
    }

    // 8. Non-finite deceleration.
    {
        const Vector<3> position(0.0, 0.0, 100.0);
        const Vector<3> velocity(0.0, 0.0, 20.0);
        assert(!predict_apogee(position, velocity, constant_deceleration(kNaN)).has_value());
        assert(!predict_apogee(position, velocity, constant_deceleration(kInf)).has_value());
    }

    // 9. Horizontal components don't affect result.
    {
        auto model = constant_deceleration(9.80665);
        auto result_a = predict_apogee(Vector<3>(0.0, 0.0, 100.0), Vector<3>(0.0, 0.0, 20.0), model);
        auto result_b = predict_apogee(Vector<3>(50.0, -30.0, 100.0), Vector<3>(5.0, 2.0, 20.0), model);
        assert(result_a.has_value());
        assert(result_b.has_value());
        assert(*result_a == *result_b);
    }

    // 10. Pluggable model swap, no rework.
    {
        const Vector<3> position(0.0, 0.0, 100.0);
        const Vector<3> velocity(0.0, 0.0, 20.0);

        auto constant_model = constant_deceleration(9.80665);
        auto velocity_dependent_model = [](const Vector<3>&, const Vector<3>& v) {
            return 9.80665 + 0.01 * v.z();
        };

        auto result_a = predict_apogee(position, velocity, constant_model);
        auto result_b = predict_apogee(position, velocity, velocity_dependent_model);

        assert(result_a.has_value());
        assert(result_b.has_value());
        assert(*result_a != *result_b);
    }

    return 0;
}
