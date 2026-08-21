#include <cassert>
#include <cmath>

#include "gnc/frames/euler_angles.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
    using gnc::frames::EulerAngles;

    // 1. Default/zero construction.
    {
        assert(nearly_equal(EulerAngles().yaw(), 0.0));
        assert(nearly_equal(EulerAngles().pitch(), 0.0));
        assert(nearly_equal(EulerAngles().roll(), 0.0));

        assert(nearly_equal(EulerAngles::zero().yaw(), 0.0));
        assert(nearly_equal(EulerAngles::zero().pitch(), 0.0));
        assert(nearly_equal(EulerAngles::zero().roll(), 0.0));
    }

    // 2. Explicit construction, no wrapping.
    {
        EulerAngles e(0.3, -0.2, 1.1);
        assert(nearly_equal(e.yaw(), 0.3));
        assert(nearly_equal(e.pitch(), -0.2));
        assert(nearly_equal(e.roll(), 1.1));
    }

    return 0;
}
