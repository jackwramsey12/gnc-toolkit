#include <cassert>
#include <cmath>

#include "gnc/frames/dcm.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

bool vectors_nearly_equal(const gnc::math::Vector<3>& a,
                           const gnc::math::Vector<3>& b,
                           double tol = 1e-9)
{
    return nearly_equal(a(0), b(0), tol) && nearly_equal(a(1), b(1), tol) &&
           nearly_equal(a(2), b(2), tol);
}

bool matrices_nearly_equal(const gnc::math::Matrix<3, 3>& a,
                            const gnc::math::Matrix<3, 3>& b,
                            double tol = 1e-9)
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            if (!nearly_equal(a(r, c), b(r, c), tol)) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace

int main()
{
    using gnc::frames::DCM;
    using gnc::math::Matrix;
    using gnc::math::Vector;

    // 1. Identity construction.
    {
        assert(matrices_nearly_equal(DCM().matrix(), Matrix<3, 3>::Identity()));
        assert(matrices_nearly_equal(DCM::identity().matrix(), Matrix<3, 3>::Identity()));
    }

    // 2. Identity rotate is a no-op.
    {
        Vector<3> v{1.0, 2.0, 3.0};
        assert(vectors_nearly_equal(DCM::identity().rotate(v), v));
    }

    // 3. from_matrix() success.
    {
        Matrix<3, 3> m;
        m << 0.0, 1.0, 0.0,
             -1.0, 0.0, 0.0,
             0.0, 0.0, 1.0;

        auto result = DCM::from_matrix(m);
        assert(result.has_value());
        assert(matrices_nearly_equal(result->matrix(), m));
    }

    // 4. from_matrix() failure -- non-orthonormal.
    {
        Matrix<3, 3> m;
        m << 0.0, 2.0, 0.0,
             -1.0, 0.0, 0.0,
             0.0, 0.0, 1.0;

        auto result = DCM::from_matrix(m);
        assert(!result.has_value());
    }

    // 5. from_matrix() failure -- reflection (det = -1).
    {
        Matrix<3, 3> m = Matrix<3, 3>::Identity();
        m.row(0) *= -1.0;

        auto result = DCM::from_matrix(m);
        assert(!result.has_value());
    }

    // 6. from_axis_angle() worked 90-degree-about-Z example.
    {
        Vector<3> axis{0.0, 0.0, 1.0};
        auto result = DCM::from_axis_angle(axis, M_PI / 2.0);
        assert(result.has_value());

        Vector<3> rotated = result->rotate(Vector<3>{1.0, 0.0, 0.0});
        assert(vectors_nearly_equal(rotated, Vector<3>{0.0, -1.0, 0.0}));
    }

    // 7. from_axis_angle() zero-axis failure.
    {
        Vector<3> axis{0.0, 0.0, 0.0};
        auto result = DCM::from_axis_angle(axis, M_PI / 2.0);
        assert(!result.has_value());
    }

    // 8. from_axis_angle() internal normalization.
    {
        Vector<3> v{1.0, 2.0, 3.0};
        auto scaled = DCM::from_axis_angle(Vector<3>{2.0, 0.0, 0.0}, M_PI / 2.0);
        auto unit = DCM::from_axis_angle(Vector<3>{1.0, 0.0, 0.0}, M_PI / 2.0);
        assert(scaled.has_value());
        assert(unit.has_value());
        assert(vectors_nearly_equal(scaled->rotate(v), unit->rotate(v)));
    }

    // 9. compose() order identity.
    {
        DCM a = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value();
        DCM b = DCM::from_axis_angle(Vector<3>{1.0, 0.0, 0.0}, M_PI / 2.0).value();
        Vector<3> v{1.0, 0.0, 0.0};

        assert(vectors_nearly_equal(a.compose(b).rotate(v), b.rotate(a.rotate(v))));
    }

    // 10. is_orthonormal() true cases.
    {
        assert(DCM::identity().is_orthonormal());
        DCM d = DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, 1.234).value();
        assert(d.is_orthonormal());
    }

    // 11. inverse() of identity is identity.
    {
        Vector<3> v{1.0, 2.0, 3.0};
        assert(vectors_nearly_equal(DCM::identity().inverse().rotate(v), v));
    }

    // 12. inverse() round-trip.
    {
        DCM d = DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, 1.234).value();
        Vector<3> v{1.0, 2.0, 3.0};
        assert(vectors_nearly_equal(d.inverse().rotate(d.rotate(v)), v));
    }

    return 0;
}
