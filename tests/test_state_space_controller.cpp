#include <cassert>
#include <cmath>
#include <limits>

#include "gnc/control/state_space_controller.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
    using gnc::control::control_law;
    using gnc::math::Matrix;
    using gnc::math::Vector;

    // 1. Identity gain, 2-state.
    {
        Matrix<2, 2> K = Matrix<2, 2>::Identity();
        Vector<2> x(2.0, 3.0);

        auto result = control_law(K, x);
        assert(result.has_value());
        assert(nearly_equal((*result)(0), -2.0));
        assert(nearly_equal((*result)(1), -3.0));
    }

    // 2. Single-input, 3-state — non-square gain matrix.
    {
        Matrix<1, 3> K;
        K << 1.0, 2.0, 3.0;
        Vector<3> x(1.0, 1.0, 1.0);

        auto result = control_law(K, x);
        assert(result.has_value());
        assert(nearly_equal((*result)(0), -6.0));
    }

    // 3. General multi-input, non-square, 3-state.
    //    Kx = (1*1 + 0*2 + 2*3, 0*1 + 1*2 + 1*3) = (7, 5), so u = (-7, -5).
    {
        Matrix<2, 3> K;
        K << 1.0, 0.0, 2.0,
             0.0, 1.0, 1.0;
        Vector<3> x(1.0, 2.0, 3.0);

        auto result = control_law(K, x);
        assert(result.has_value());
        assert(nearly_equal((*result)(0), -7.0));
        assert(nearly_equal((*result)(1), -5.0));
    }

    // 4. Zero state vector.
    {
        Matrix<2, 2> K = Matrix<2, 2>::Identity();
        Vector<2> x = Vector<2>::Zero();

        auto result = control_law(K, x);
        assert(result.has_value());
        assert(nearly_equal((*result)(0), 0.0));
        assert(nearly_equal((*result)(1), 0.0));
    }

    // 5. Zero gain matrix — all-zero but finite is not degenerate.
    {
        Matrix<2, 2> K = Matrix<2, 2>::Zero();
        Vector<2> x(5.0, -3.0);

        auto result = control_law(K, x);
        assert(result.has_value());
        assert(nearly_equal((*result)(0), 0.0));
        assert(nearly_equal((*result)(1), 0.0));
    }

    // 6. Non-finite K.
    {
        Matrix<2, 2> K = Matrix<2, 2>::Identity();
        K(0, 1) = std::nan("");
        Vector<2> x(1.0, 1.0);

        auto result = control_law(K, x);
        assert(!result.has_value());
    }

    // 7. Non-finite x.
    {
        Matrix<2, 2> K = Matrix<2, 2>::Identity();
        Vector<2> x(1.0, std::numeric_limits<double>::infinity());

        auto result = control_law(K, x);
        assert(!result.has_value());
    }

    // 8. Negative gains — only the single negation in u = -Kx applies.
    //    Kx = (-3, -8), so u = (3, 8).
    {
        Matrix<2, 2> K;
        K << -1.0,  0.0,
              0.0, -2.0;
        Vector<2> x(3.0, 4.0);

        auto result = control_law(K, x);
        assert(result.has_value());
        assert(nearly_equal((*result)(0), 3.0));
        assert(nearly_equal((*result)(1), 8.0));
    }

    return 0;
}
