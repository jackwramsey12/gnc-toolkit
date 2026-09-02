#include <cassert>
#include <cmath>

#include "gnc/guidance/trajectory_target.hpp"

namespace {

constexpr double kTol = 1e-9;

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

}  // namespace

int main()
{
    using gnc::guidance::TrajectoryTarget;
    using gnc::math::Vector;

    // 1. Default construction.
    {
        TrajectoryTarget t;
        assert(vectors_nearly_equal(t.position(), Vector<3>(0.0, 0.0, 0.0), kTol));
        assert(vectors_nearly_equal(t.velocity(), Vector<3>(0.0, 0.0, 0.0), kTol));
        assert(t.altitude() == 0.0);
    }

    // 2. Explicit construction, no validation.
    {
        TrajectoryTarget t(Vector<3>(1.0, 2.0, 3.0), Vector<3>(4.0, 5.0, 6.0));
        assert(vectors_nearly_equal(t.position(), Vector<3>(1.0, 2.0, 3.0), kTol));
        assert(vectors_nearly_equal(t.velocity(), Vector<3>(4.0, 5.0, 6.0), kTol));
    }

    // 3. Negative altitude stored unchanged.
    {
        TrajectoryTarget t(Vector<3>(0.0, 0.0, -50.0), Vector<3>::Zero());
        assert(t.altitude() == -50.0);
    }

    // 4. apogee() factory.
    {
        TrajectoryTarget t = TrajectoryTarget::apogee(1000.0);
        assert(vectors_nearly_equal(t.position(), Vector<3>(0.0, 0.0, 1000.0), kTol));
        assert(vectors_nearly_equal(t.velocity(), Vector<3>(0.0, 0.0, 0.0), kTol));
        assert(t.altitude() == 1000.0);
    }

    // 5. apogee() with a negative altitude.
    {
        assert(TrajectoryTarget::apogee(-10.0).altitude() == -10.0);
    }

    // 6. altitude() derives from position().z().
    {
        TrajectoryTarget a(Vector<3>(10.0, -20.0, 305.0), Vector<3>::Zero());
        assert(a.altitude() == a.position().z());
        assert(a.altitude() == 305.0);

        TrajectoryTarget b(Vector<3>(-1.0, 2.0, -75.5), Vector<3>::Zero());
        assert(b.altitude() == b.position().z());
        assert(b.altitude() == -75.5);
    }

    return 0;
}
