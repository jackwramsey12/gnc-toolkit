#include <cassert>
#include <cmath>

#include "gnc/frames/euler_conversions.hpp"
#include "gnc/frames/quaternion_dcm.hpp"

namespace {

double radians(double degrees)
{
    return degrees * M_PI / 180.0;
}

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

bool quaternions_nearly_equal(const gnc::frames::Quaternion& a,
                               const gnc::frames::Quaternion& b,
                               double tol = 1e-9)
{
    return nearly_equal(a.w(), b.w(), tol) && nearly_equal(a.x(), b.x(), tol) &&
           nearly_equal(a.y(), b.y(), tol) && nearly_equal(a.z(), b.z(), tol);
}

bool eulers_nearly_equal(const gnc::frames::EulerAngles& a,
                          const gnc::frames::EulerAngles& b,
                          double tol = 1e-9)
{
    return nearly_equal(a.yaw(), b.yaw(), tol) && nearly_equal(a.pitch(), b.pitch(), tol) &&
           nearly_equal(a.roll(), b.roll(), tol);
}

}  // namespace

int main()
{
    using gnc::frames::DCM;
    using gnc::frames::dcm_to_euler;
    using gnc::frames::dcm_to_quaternion;
    using gnc::frames::EulerAngles;
    using gnc::frames::euler_to_dcm;
    using gnc::frames::euler_to_quaternion;
    using gnc::frames::Quaternion;
    using gnc::frames::quaternion_to_euler;
    using gnc::math::Matrix;
    using gnc::math::Vector;

    const EulerAngles multi_axis(radians(30.0), radians(20.0), radians(10.0));

    // 1. euler_to_dcm() zero rotation is identity.
    {
        DCM result = euler_to_dcm(EulerAngles::zero());
        assert(matrices_nearly_equal(result.matrix(), Matrix<3, 3>::Identity()));
    }

    // 2. euler_to_dcm() single-axis cross-checks against spec 2.
    {
        DCM yaw_only = euler_to_dcm(EulerAngles(M_PI / 2.0, 0.0, 0.0));
        DCM expected_yaw = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value();
        assert(matrices_nearly_equal(yaw_only.matrix(), expected_yaw.matrix()));

        DCM pitch_only = euler_to_dcm(EulerAngles(0.0, M_PI / 2.0, 0.0));
        DCM expected_pitch = DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, M_PI / 2.0).value();
        assert(matrices_nearly_equal(pitch_only.matrix(), expected_pitch.matrix()));

        DCM roll_only = euler_to_dcm(EulerAngles(0.0, 0.0, M_PI / 2.0));
        DCM expected_roll = DCM::from_axis_angle(Vector<3>{1.0, 0.0, 0.0}, M_PI / 2.0).value();
        assert(matrices_nearly_equal(roll_only.matrix(), expected_roll.matrix()));
    }

    // 3. euler_to_dcm() worked multi-axis example.
    {
        DCM result = euler_to_dcm(multi_axis);

        Matrix<3, 3> expected;
        expected << 0.813797681349, 0.469846310393, -0.342020143326,
            -0.440969610530, 0.882564119259, 0.163175911167,
            0.378522306370, 0.018028311236, 0.925416578398;

        assert(matrices_nearly_equal(result.matrix(), expected));

        Vector<3> rotated = result.rotate(Vector<3>{1.0, 0.0, 0.0});
        assert(vectors_nearly_equal(
            rotated, Vector<3>{0.813797681349, -0.440969610530, 0.378522306370}));
    }

    // 4. dcm_to_euler() round-trips the multi-axis example.
    {
        auto result = dcm_to_euler(euler_to_dcm(multi_axis));
        assert(result.has_value());
        assert(eulers_nearly_equal(result.value(), multi_axis));
    }

    // 5. dcm_to_euler() gimbal lock, both signs.
    {
        auto positive = dcm_to_euler(DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, M_PI / 2.0).value());
        assert(!positive.has_value());

        auto negative = dcm_to_euler(DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, -M_PI / 2.0).value());
        assert(!negative.has_value());
    }

    // 6. dcm_to_euler() non-gimbal-lock single-axis cross-check.
    {
        auto result = dcm_to_euler(DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value());
        assert(result.has_value());
        assert(eulers_nearly_equal(result.value(), EulerAngles(M_PI / 2.0, 0.0, 0.0)));
    }

    // 7. euler_to_quaternion() zero rotation is identity.
    {
        Quaternion result = euler_to_quaternion(EulerAngles::zero());
        assert(quaternions_nearly_equal(result, Quaternion::identity()));
    }

    // 8. euler_to_quaternion() consistency with euler_to_dcm() + dcm_to_quaternion().
    {
        Quaternion result = euler_to_quaternion(multi_axis);
        Quaternion expected = dcm_to_quaternion(euler_to_dcm(multi_axis));
        assert(quaternions_nearly_equal(result, expected));
    }

    // 9. quaternion_to_euler() zero-magnitude failure.
    {
        auto result = quaternion_to_euler(Quaternion(0.0, 0.0, 0.0, 0.0));
        assert(!result.has_value());
    }

    // 10. quaternion_to_euler() gimbal lock failure.
    {
        DCM gimbal_lock_dcm = DCM::from_axis_angle(Vector<3>{0.0, 1.0, 0.0}, M_PI / 2.0).value();
        auto result = quaternion_to_euler(dcm_to_quaternion(gimbal_lock_dcm));
        assert(!result.has_value());
    }

    // 11. Quaternion round trip for a non-gimbal-lock case.
    {
        auto result = quaternion_to_euler(euler_to_quaternion(multi_axis));
        assert(result.has_value());
        assert(eulers_nearly_equal(result.value(), multi_axis));
    }

    return 0;
}
