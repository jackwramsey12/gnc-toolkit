#include <cassert>
#include <cmath>

#include "gnc/frames/geodetic.hpp"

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
    using gnc::frames::ecef_to_geodetic;
    using gnc::frames::geodetic_to_ecef;
    using gnc::frames::GeodeticPosition;
    using gnc::math::Vector;

    // 1. Default/zero construction.
    {
        assert(GeodeticPosition().latitude() == 0.0);
        assert(GeodeticPosition().longitude() == 0.0);
        assert(GeodeticPosition().altitude() == 0.0);

        assert(GeodeticPosition::zero().latitude() == 0.0);
        assert(GeodeticPosition::zero().longitude() == 0.0);
        assert(GeodeticPosition::zero().altitude() == 0.0);
    }

    // 2. Explicit construction, no validation.
    {
        GeodeticPosition g(1.5, -2.5, 100.0);
        assert(g.latitude() == 1.5);
        assert(g.longitude() == -2.5);
        assert(g.altitude() == 100.0);

        GeodeticPosition out_of_range(4.0, 0.0, 0.0);
        assert(out_of_range.latitude() == 4.0);
    }

    // 3. geodetic_to_ecef() at the equator/prime meridian.
    {
        Vector<3> ecef = geodetic_to_ecef(GeodeticPosition(0.0, 0.0, 0.0));
        assert(vectors_nearly_equal(ecef, Vector<3>{6378137.0, 0.0, 0.0}, kLengthTol));
    }

    // 4. geodetic_to_ecef() at the north pole.
    {
        Vector<3> ecef = geodetic_to_ecef(GeodeticPosition(M_PI / 2.0, 0.0, 0.0));
        assert(vectors_nearly_equal(ecef, Vector<3>{0.0, 0.0, 6356752.314245}, kLengthTol));
    }

    // 5. geodetic_to_ecef() altitude offset.
    {
        Vector<3> ecef = geodetic_to_ecef(GeodeticPosition(0.0, 0.0, 1000.0));
        assert(vectors_nearly_equal(ecef, Vector<3>{6379137.0, 0.0, 0.0}, kLengthTol));
    }

    // 6. ecef_to_geodetic() origin failure.
    {
        auto result = ecef_to_geodetic(Vector<3>{0.0, 0.0, 0.0});
        assert(!result.has_value());
    }

    // 7. ecef_to_geodetic() inverts the equator worked example.
    {
        auto result = ecef_to_geodetic(Vector<3>{6378137.0, 0.0, 0.0});
        assert(result.has_value());
        assert(nearly_equal(result->latitude(), 0.0, kAngleTol));
        assert(nearly_equal(result->longitude(), 0.0, kAngleTol));
        assert(nearly_equal(result->altitude(), 0.0, kLengthTol));
    }

    // 8. Round trip, non-trivial point.
    {
        GeodeticPosition g(radians(28.5), radians(-80.6), 100.0);
        auto result = ecef_to_geodetic(geodetic_to_ecef(g));
        assert(result.has_value());
        assert(nearly_equal(result->latitude(), g.latitude(), kAngleTol));
        assert(nearly_equal(result->longitude(), g.longitude(), kAngleTol));
        assert(nearly_equal(result->altitude(), g.altitude(), kLengthTol));
    }

    // 9. Round trip, second non-trivial point (southern hemisphere).
    {
        GeodeticPosition g(radians(-33.9), radians(151.2), 500.0);
        auto result = ecef_to_geodetic(geodetic_to_ecef(g));
        assert(result.has_value());
        assert(nearly_equal(result->latitude(), g.latitude(), kAngleTol));
        assert(nearly_equal(result->longitude(), g.longitude(), kAngleTol));
        assert(nearly_equal(result->altitude(), g.altitude(), kLengthTol));
    }

    return 0;
}
