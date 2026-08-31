#include <cassert>
#include <cmath>

#include "gnc/frames/ecef_eci.hpp"

namespace {

constexpr double kAngleTol = 1e-9;
constexpr double kRotationTol = 1e-6;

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

bool matrices_nearly_equal(const gnc::math::Matrix<3, 3>& a,
                            const gnc::math::Matrix<3, 3>& b,
                            double tol)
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
    using gnc::frames::EcefEciFrame;
    using gnc::frames::kEarthRotationRateRadPerSec;
    using gnc::math::Matrix;
    using gnc::math::Vector;

    // 1. Default/identity construction.
    {
        EcefEciFrame frame;
        EcefEciFrame frame_identity = EcefEciFrame::identity();
        assert(matrices_nearly_equal(frame.dcm().matrix(), Matrix<3, 3>::Identity(), kAngleTol));
        assert(matrices_nearly_equal(
            frame_identity.dcm().matrix(), Matrix<3, 3>::Identity(), kAngleTol));
        assert(frame.elapsed_seconds() == 0.0);
        assert(frame_identity.elapsed_seconds() == 0.0);
    }

    // 2. Identity rotate_to_eci()/rotate_to_ecef() are no-ops.
    {
        EcefEciFrame frame = EcefEciFrame::identity();
        Vector<3> v{1.0, 2.0, 3.0};
        assert(vectors_nearly_equal(frame.rotate_to_eci(v), v, kAngleTol));
        assert(vectors_nearly_equal(frame.rotate_to_ecef(v), v, kAngleTol));
    }

    double quarter_elapsed_s = (M_PI / 2.0) / kEarthRotationRateRadPerSec;

    // 3. Quarter-rotation worked example, ECEF->ECI.
    {
        EcefEciFrame frame(quarter_elapsed_s);
        assert(vectors_nearly_equal(
            frame.rotate_to_eci(Vector<3>{1.0, 0.0, 0.0}), Vector<3>{0.0, 1.0, 0.0}, kRotationTol));
    }

    // 4. Quarter-rotation worked example, ECI->ECEF.
    {
        EcefEciFrame frame(quarter_elapsed_s);
        assert(vectors_nearly_equal(
            frame.rotate_to_ecef(Vector<3>{0.0, 1.0, 0.0}), Vector<3>{1.0, 0.0, 0.0}, kRotationTol));
    }

    // 5. Orthonormality holds across elapsed_s values.
    {
        assert(EcefEciFrame(0.0).dcm().is_orthonormal());
        assert(EcefEciFrame(quarter_elapsed_s).dcm().is_orthonormal());
        assert(EcefEciFrame(1.0e7).dcm().is_orthonormal());
    }

    // 6. Round trip, positive elapsed_s.
    {
        EcefEciFrame frame(1234.5);
        Vector<3> v{2.0, -1.0, 0.5};
        assert(vectors_nearly_equal(frame.rotate_to_ecef(frame.rotate_to_eci(v)), v, kAngleTol));
    }

    // 7. Round trip, negative elapsed_s.
    {
        EcefEciFrame frame(-1234.5);
        Vector<3> v{2.0, -1.0, 0.5};
        Vector<3> v_eci = frame.rotate_to_eci(v);
        assert(!std::isnan(v_eci(0)) && !std::isnan(v_eci(1)) && !std::isnan(v_eci(2)));
        assert(vectors_nearly_equal(frame.rotate_to_ecef(v_eci), v, kAngleTol));
    }

    // 8. elapsed_seconds() accessor.
    {
        assert(EcefEciFrame(42.0).elapsed_seconds() == 42.0);
    }

    // 9. dcm() accessor matches direct construction.
    {
        EcefEciFrame frame(1234.5);
        Vector<3> v{2.0, -1.0, 0.5};
        assert(vectors_nearly_equal(frame.rotate_to_eci(v), frame.dcm().rotate(v), kAngleTol));
    }

    return 0;
}
