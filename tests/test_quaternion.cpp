#include <cassert>
#include <cmath>

#include "gnc/frames/quaternion.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

bool quaternions_nearly_equal(const gnc::frames::Quaternion& a,
                               const gnc::frames::Quaternion& b,
                               double tol = 1e-9)
{
    return nearly_equal(a.w(), b.w(), tol) && nearly_equal(a.x(), b.x(), tol) &&
           nearly_equal(a.y(), b.y(), tol) && nearly_equal(a.z(), b.z(), tol);
}

}  // namespace

int main()
{
    using gnc::frames::Quaternion;
    using gnc::math::Vector;

    // 1. Identity construction.
    {
        Quaternion q1;
        assert(nearly_equal(q1.w(), 1.0));
        assert(nearly_equal(q1.x(), 0.0));
        assert(nearly_equal(q1.y(), 0.0));
        assert(nearly_equal(q1.z(), 0.0));

        Quaternion q2 = Quaternion::identity();
        assert(nearly_equal(q2.w(), 1.0));
        assert(nearly_equal(q2.x(), 0.0));
        assert(nearly_equal(q2.y(), 0.0));
        assert(nearly_equal(q2.z(), 0.0));
    }

    // 2. No auto-normalize on construction.
    {
        Quaternion q(2.0, 0.0, 0.0, 0.0);
        assert(nearly_equal(q.w(), 2.0));
    }

    // 3. normalized() success.
    {
        Quaternion q(2.0, 0.0, 0.0, 0.0);
        auto result = q.normalized();
        assert(result.has_value());
        assert(quaternions_nearly_equal(*result, Quaternion(1.0, 0.0, 0.0, 0.0)));
    }

    // 4. normalized() zero-magnitude failure.
    {
        Quaternion q(0.0, 0.0, 0.0, 0.0);
        auto result = q.normalized();
        assert(!result.has_value());
    }

    // 5. conjugate().
    {
        Quaternion q(0.5, 0.5, 0.5, 0.5);
        Quaternion result = q.conjugate();
        assert(quaternions_nearly_equal(result, Quaternion(0.5, -0.5, -0.5, -0.5)));
    }

    // 6. compose() order sensitivity.
    {
        const double s = std::sqrt(2.0) / 2.0;
        Quaternion q_ab(s, 0.0, 0.0, s);
        Quaternion q_bc(s, s, 0.0, 0.0);

        Quaternion ab_then_bc = q_ab.compose(q_bc);
        assert(quaternions_nearly_equal(ab_then_bc, Quaternion(0.5, 0.5, 0.5, 0.5)));

        Quaternion bc_then_ab = q_bc.compose(q_ab);
        assert(quaternions_nearly_equal(bc_then_ab, Quaternion(0.5, 0.5, -0.5, 0.5)));
    }

    // 7. rotate() passive convention.
    {
        const double s = std::sqrt(2.0) / 2.0;
        Quaternion q(s, 0.0, 0.0, s);
        Vector<3> v{1.0, 0.0, 0.0};

        Vector<3> result = q.rotate(v);
        assert(nearly_equal(result(0), 0.0));
        assert(nearly_equal(result(1), -1.0));
        assert(nearly_equal(result(2), 0.0));
    }

    // 8. rotate() identity is a no-op.
    {
        Vector<3> v{1.0, 2.0, 3.0};
        Vector<3> result = Quaternion::identity().rotate(v);
        assert(nearly_equal(result(0), 1.0));
        assert(nearly_equal(result(1), 2.0));
        assert(nearly_equal(result(2), 3.0));
    }

    return 0;
}
