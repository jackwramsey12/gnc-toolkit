#include <cassert>
#include <cmath>

#include "gnc/math/linalg.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
    using gnc::math::Matrix;
    using gnc::math::Vector;

    // 1. Vector construction & element access.
    {
        Vector<3> v(1.0, 2.0, 3.0);
        assert(v(0) == 1.0);
        assert(v(1) == 2.0);
        assert(v(2) == 3.0);
    }

    // 2. Vector add.
    {
        Vector<3> result = Vector<3>(1.0, 2.0, 3.0) + Vector<3>(4.0, 5.0, 6.0);
        Vector<3> expected(5.0, 7.0, 9.0);
        assert(nearly_equal(result(0), expected(0)));
        assert(nearly_equal(result(1), expected(1)));
        assert(nearly_equal(result(2), expected(2)));
    }

    // 3. Vector subtract.
    {
        Vector<3> result = Vector<3>(4.0, 5.0, 6.0) - Vector<3>(1.0, 2.0, 3.0);
        Vector<3> expected(3.0, 3.0, 3.0);
        assert(nearly_equal(result(0), expected(0)));
        assert(nearly_equal(result(1), expected(1)));
        assert(nearly_equal(result(2), expected(2)));
    }

    // 4. Vector scale.
    {
        Vector<3> expected(2.0, 4.0, 6.0);

        Vector<3> result_right = Vector<3>(1.0, 2.0, 3.0) * 2.0;
        assert(nearly_equal(result_right(0), expected(0)));
        assert(nearly_equal(result_right(1), expected(1)));
        assert(nearly_equal(result_right(2), expected(2)));

        Vector<3> result_left = 2.0 * Vector<3>(1.0, 2.0, 3.0);
        assert(nearly_equal(result_left(0), expected(0)));
        assert(nearly_equal(result_left(1), expected(1)));
        assert(nearly_equal(result_left(2), expected(2)));
    }

    // 5. Vector dot — orthogonal case.
    {
        double result = Vector<3>(1.0, 0.0, 0.0).dot(Vector<3>(0.0, 1.0, 0.0));
        assert(nearly_equal(result, 0.0));
    }

    // 6. Vector dot — general case.
    {
        double result = Vector<3>(1.0, 2.0, 3.0).dot(Vector<3>(4.0, 5.0, 6.0));
        assert(nearly_equal(result, 32.0));
    }

    // 7. Vector magnitude.
    {
        double result = Vector<3>(3.0, 4.0, 0.0).norm();
        assert(nearly_equal(result, 5.0));
    }

    // 8. Vector normalize (non-mutating).
    {
        Vector<3> original(3.0, 4.0, 0.0);
        Vector<3> normalized = original.normalized();
        assert(nearly_equal(normalized.norm(), 1.0));
        assert(nearly_equal(original.norm(), 5.0));
    }

    // 9. Vector normalize (mutating).
    {
        Vector<3> v(3.0, 4.0, 0.0);
        v.normalize();
        assert(nearly_equal(v.norm(), 1.0));
    }

    // 10. Matrix construction & element access.
    Matrix<2, 3> m;
    m << 1.0, 2.0, 3.0,
         4.0, 5.0, 6.0;
    {
        assert(m(0, 0) == 1.0);
        assert(m(0, 1) == 2.0);
        assert(m(0, 2) == 3.0);
        assert(m(1, 0) == 4.0);
        assert(m(1, 1) == 5.0);
        assert(m(1, 2) == 6.0);
    }

    // 11. Matrix-vector multiply.
    {
        Vector<3> v(1.0, 1.0, 1.0);
        Vector<2> result = m * v;
        Vector<2> expected(6.0, 15.0);
        assert(nearly_equal(result(0), expected(0)));
        assert(nearly_equal(result(1), expected(1)));
    }

    // 12. Matrix-matrix multiply (rectangular).
    {
        Matrix<3, 2> rhs;
        rhs << 1.0, 0.0,
               0.0, 1.0,
               1.0, 1.0;

        Matrix<2, 2> result = m * rhs;
        Matrix<2, 2> expected;
        expected << 4.0, 5.0,
                    10.0, 11.0;

        assert(nearly_equal(result(0, 0), expected(0, 0)));
        assert(nearly_equal(result(0, 1), expected(0, 1)));
        assert(nearly_equal(result(1, 0), expected(1, 0)));
        assert(nearly_equal(result(1, 1), expected(1, 1)));
    }

    // 13. Matrix transpose.
    {
        Matrix<3, 2> result = m.transpose();
        Matrix<3, 2> expected;
        expected << 1.0, 4.0,
                    2.0, 5.0,
                    3.0, 6.0;

        assert(nearly_equal(result(0, 0), expected(0, 0)));
        assert(nearly_equal(result(0, 1), expected(0, 1)));
        assert(nearly_equal(result(1, 0), expected(1, 0)));
        assert(nearly_equal(result(1, 1), expected(1, 1)));
        assert(nearly_equal(result(2, 0), expected(2, 0)));
        assert(nearly_equal(result(2, 1), expected(2, 1)));
    }

    // 14. Matrix add/subtract/scale.
    {
        Matrix<2, 2> a;
        a << 1.0, 2.0,
             3.0, 4.0;
        Matrix<2, 2> b;
        b << 5.0, 6.0,
             7.0, 8.0;

        Matrix<2, 2> sum = a + b;
        Matrix<2, 2> expected_sum;
        expected_sum << 6.0, 8.0,
                        10.0, 12.0;
        assert(nearly_equal(sum(0, 0), expected_sum(0, 0)));
        assert(nearly_equal(sum(0, 1), expected_sum(0, 1)));
        assert(nearly_equal(sum(1, 0), expected_sum(1, 0)));
        assert(nearly_equal(sum(1, 1), expected_sum(1, 1)));

        Matrix<2, 2> diff = b - a;
        Matrix<2, 2> expected_diff;
        expected_diff << 4.0, 4.0,
                         4.0, 4.0;
        assert(nearly_equal(diff(0, 0), expected_diff(0, 0)));
        assert(nearly_equal(diff(0, 1), expected_diff(0, 1)));
        assert(nearly_equal(diff(1, 0), expected_diff(1, 0)));
        assert(nearly_equal(diff(1, 1), expected_diff(1, 1)));

        Matrix<2, 2> scaled = a * 2.0;
        Matrix<2, 2> expected_scaled;
        expected_scaled << 2.0, 4.0,
                           6.0, 8.0;
        assert(nearly_equal(scaled(0, 0), expected_scaled(0, 0)));
        assert(nearly_equal(scaled(0, 1), expected_scaled(0, 1)));
        assert(nearly_equal(scaled(1, 0), expected_scaled(1, 0)));
        assert(nearly_equal(scaled(1, 1), expected_scaled(1, 1)));
    }

    return 0;
}
