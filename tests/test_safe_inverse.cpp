#include <cassert>
#include <cmath>

#include "gnc/math/safe_inverse.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
    using gnc::math::Matrix;
    using gnc::math::safe_inverse;

    // 1. 2x2 invertible — diagonal.
    {
        Matrix<2, 2> m;
        m << 2.0, 0.0,
             0.0, 4.0;

        auto result = safe_inverse(m);
        assert(result.has_value());
        assert(nearly_equal((*result)(0, 0), 0.5));
        assert(nearly_equal((*result)(0, 1), 0.0));
        assert(nearly_equal((*result)(1, 0), 0.0));
        assert(nearly_equal((*result)(1, 1), 0.25));
    }

    // 2. 2x2 exactly singular.
    {
        Matrix<2, 2> m;
        m << 1.0, 2.0,
             2.0, 4.0;

        auto result = safe_inverse(m);
        assert(!result.has_value());
    }

    // 3. 2x2 near-singular (ill-conditioned).
    {
        Matrix<2, 2> m;
        m << 1.0, 0.0,
             0.0, 1e-20;

        auto result = safe_inverse(m);
        assert(!result.has_value());
    }

    // 4. 3x3 invertible — diagonal.
    {
        Matrix<3, 3> m;
        m << 2.0, 0.0, 0.0,
             0.0, 4.0, 0.0,
             0.0, 0.0, 5.0;

        auto result = safe_inverse(m);
        assert(result.has_value());
        assert(nearly_equal((*result)(0, 0), 0.5));
        assert(nearly_equal((*result)(1, 1), 0.25));
        assert(nearly_equal((*result)(2, 2), 0.2));
    }

    // 5. 3x3 exactly singular.
    {
        Matrix<3, 3> m;
        m << 1.0, 2.0, 3.0,
             4.0, 5.0, 6.0,
             7.0, 8.0, 9.0;

        auto result = safe_inverse(m);
        assert(!result.has_value());
    }

    // 6. 6x6 invertible — diagonal.
    {
        Matrix<6, 6> m = Matrix<6, 6>::Zero();
        for (int i = 0; i < 6; ++i) {
            m(i, i) = static_cast<double>(i + 1);
        }

        auto result = safe_inverse(m);
        assert(result.has_value());
        assert(nearly_equal((*result)(0, 0), 1.0));
        assert(nearly_equal((*result)(1, 1), 0.5));
        assert(nearly_equal((*result)(2, 2), 1.0 / 3.0));
        assert(nearly_equal((*result)(3, 3), 0.25));
        assert(nearly_equal((*result)(4, 4), 0.2));
        assert(nearly_equal((*result)(5, 5), 1.0 / 6.0));
    }

    // 7. 6x6 exactly singular.
    {
        Matrix<6, 6> m = Matrix<6, 6>::Zero();
        for (int i = 0; i < 6; ++i) {
            m(i, i) = static_cast<double>(i + 1);
        }
        m.row(5) = m.row(0);

        auto result = safe_inverse(m);
        assert(!result.has_value());
    }

    // 8. Returned value is usable.
    {
        Matrix<2, 2> m;
        m << 2.0, 0.0,
             0.0, 4.0;

        auto result = safe_inverse(m);
        assert(result.has_value());
        assert(nearly_equal((*result)(0, 0), 0.5));
        assert(nearly_equal((*result)(1, 1), 0.25));
    }

    return 0;
}
