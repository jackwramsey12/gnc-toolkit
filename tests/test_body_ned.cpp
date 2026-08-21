#include <cassert>
#include <cmath>

#include "gnc/frames/body_ned.hpp"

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
    using gnc::frames::BodyNedAttitude;
    using gnc::frames::DCM;
    using gnc::math::Matrix;
    using gnc::math::Vector;

    // 1. Default/identity construction.
    {
        assert(matrices_nearly_equal(BodyNedAttitude().dcm().matrix(), Matrix<3, 3>::Identity()));
        assert(matrices_nearly_equal(BodyNedAttitude::identity().dcm().matrix(),
                                      Matrix<3, 3>::Identity()));
    }

    // 2. Identity to_ned()/to_body() are no-ops.
    {
        Vector<3> v{1.0, 2.0, 3.0};
        assert(vectors_nearly_equal(BodyNedAttitude::identity().to_ned(v), v));
        assert(vectors_nearly_equal(BodyNedAttitude::identity().to_body(v), v));
    }

    // 3. dcm() accessor round-trip.
    {
        DCM d = DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, 1.234).value();
        assert(matrices_nearly_equal(BodyNedAttitude(d).dcm().matrix(), d.matrix()));
    }

    // 4. to_ned() worked 90-degree-about-Z example.
    {
        BodyNedAttitude attitude(
            DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value());
        Vector<3> rotated = attitude.to_ned(Vector<3>{1.0, 0.0, 0.0});
        assert(vectors_nearly_equal(rotated, Vector<3>{0.0, -1.0, 0.0}));
    }

    // 5. to_body() is the inverse of to_ned().
    {
        BodyNedAttitude attitude(
            DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value());
        Vector<3> v{2.0, -1.0, 0.5};
        assert(vectors_nearly_equal(attitude.to_body(attitude.to_ned(v)), v));
    }

    // 6. to_ned() is the inverse of to_body().
    {
        BodyNedAttitude attitude(
            DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value());
        Vector<3> v{2.0, -1.0, 0.5};
        assert(vectors_nearly_equal(attitude.to_ned(attitude.to_body(v)), v));
    }

    // 7. to_body() matches dcm().inverse().rotate() directly.
    {
        BodyNedAttitude attitude(
            DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value());
        Vector<3> v{1.0, 0.0, 0.0};
        assert(vectors_nearly_equal(attitude.to_body(v), attitude.dcm().inverse().rotate(v)));
    }

    return 0;
}
