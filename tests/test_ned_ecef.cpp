#include <cassert>
#include <cmath>

#include "gnc/frames/ned_ecef.hpp"

namespace {

constexpr double kAngleTol = 1e-9;
constexpr double kLengthTol = 1e-6;

bool nearly_equal(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

bool vectors_nearly_equal(const gnc::math::Vector<3>& a,
                           const gnc::math::Vector<3>& b,
                           double tol)
{
    return nearly_equal(a(0), b(0), tol) && nearly_equal(a(1), b(1), tol) &&
           nearly_equal(a(2), b(2), tol);
}

double radians(double degrees)
{
    return degrees * M_PI / 180.0;
}

}  // namespace

int main()
{
    using gnc::frames::geodetic_to_ecef;
    using gnc::frames::GeodeticPosition;
    using gnc::frames::NedEcefFrame;
    using gnc::math::Vector;

    NedEcefFrame frame(GeodeticPosition(0.0, 0.0, 0.0));

    // 1. Worked North/East/Down example at the equator/prime meridian.
    {
        assert(vectors_nearly_equal(
            frame.rotate_to_ecef(Vector<3>{1.0, 0.0, 0.0}), Vector<3>{0.0, 0.0, 1.0}, kAngleTol));
        assert(vectors_nearly_equal(
            frame.rotate_to_ecef(Vector<3>{0.0, 1.0, 0.0}), Vector<3>{0.0, 1.0, 0.0}, kAngleTol));
        assert(vectors_nearly_equal(
            frame.rotate_to_ecef(Vector<3>{0.0, 0.0, 1.0}), Vector<3>{-1.0, 0.0, 0.0}, kAngleTol));
    }

    // 2. origin() matches geodetic_to_ecef(reference()).
    {
        assert(vectors_nearly_equal(
            frame.origin(), geodetic_to_ecef(frame.reference()), kLengthTol));
        assert(vectors_nearly_equal(frame.origin(), Vector<3>{6378137.0, 0.0, 0.0}, kLengthTol));
    }

    // 3. position_to_ecef() of the local origin.
    {
        assert(vectors_nearly_equal(
            frame.position_to_ecef(Vector<3>{0.0, 0.0, 0.0}), frame.origin(), kLengthTol));
    }

    // 4. position_to_ecef() worked example.
    {
        assert(vectors_nearly_equal(frame.position_to_ecef(Vector<3>{1.0, 0.0, 0.0}),
                                     Vector<3>{6378137.0, 0.0, 1.0},
                                     kLengthTol));
    }

    NedEcefFrame frame2(GeodeticPosition(radians(45.0), radians(-122.0), 50.0));

    // 5. Free-vector round trip at a non-trivial reference point.
    {
        Vector<3> v{2.0, -1.0, 0.5};
        assert(vectors_nearly_equal(
            frame2.rotate_to_ned(frame2.rotate_to_ecef(v)), v, kAngleTol));
    }

    // 6. Absolute-position round trip at the same reference point.
    {
        Vector<3> p{10.0, -5.0, 2.0};
        assert(vectors_nearly_equal(
            frame2.position_to_ned(frame2.position_to_ecef(p)), p, kLengthTol));
    }

    // 7. position_to_ecef() equals origin() + rotate_to_ecef().
    {
        Vector<3> v{2.0, -1.0, 0.5};
        assert(vectors_nearly_equal(frame2.position_to_ecef(v),
                                     frame2.origin() + frame2.rotate_to_ecef(v),
                                     kLengthTol));
    }

    // 8. reference() accessor round-trip.
    {
        GeodeticPosition g(0.3, -1.1, 25.0);
        NedEcefFrame frame3(g);
        assert(frame3.reference().latitude() == g.latitude());
        assert(frame3.reference().longitude() == g.longitude());
        assert(frame3.reference().altitude() == g.altitude());
    }

    // 9. dcm() is orthonormal.
    {
        assert(frame2.dcm().is_orthonormal());
    }

    return 0;
}
