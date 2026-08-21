#include <cassert>
#include <cmath>

#include "gnc/frames/quaternion_dcm.hpp"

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
    using gnc::frames::DCM;
    using gnc::frames::dcm_to_quaternion;
    using gnc::frames::Quaternion;
    using gnc::frames::quaternion_to_dcm;
    using gnc::math::Matrix;
    using gnc::math::Vector;

    const double s = std::sqrt(2.0) / 2.0;

    // 1. Identity round trip both directions.
    {
        auto dcm = quaternion_to_dcm(Quaternion::identity());
        assert(dcm.has_value());
        assert(matrices_nearly_equal(dcm->matrix(), Matrix<3, 3>::Identity()));

        Quaternion q = dcm_to_quaternion(DCM::identity());
        assert(quaternions_nearly_equal(q, Quaternion::identity()));
    }

    // 2. quaternion_to_dcm() zero-magnitude failure.
    {
        auto result = quaternion_to_dcm(Quaternion(0.0, 0.0, 0.0, 0.0));
        assert(!result.has_value());
    }

    // 3. Quaternion->DCM worked 90-degree-about-Z example, cross-checked
    // against spec 2.
    {
        auto result = quaternion_to_dcm(Quaternion(s, 0.0, 0.0, s));
        assert(result.has_value());

        DCM expected = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value();
        assert(matrices_nearly_equal(result->matrix(), expected.matrix()));
    }

    // 4. DCM->Quaternion worked 90-degree-about-Z example, cross-checked
    // against spec 1.
    {
        DCM dcm = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value();
        Quaternion result = dcm_to_quaternion(dcm);
        assert(quaternions_nearly_equal(result, Quaternion(s, 0.0, 0.0, s)));
    }

    // 5. Double-cover -- q and -q map to the same DCM.
    {
        Quaternion q(s, 0.0, 0.0, s);
        Quaternion neg_q(-s, 0.0, 0.0, -s);

        auto dcm_q = quaternion_to_dcm(q);
        auto dcm_neg_q = quaternion_to_dcm(neg_q);
        assert(dcm_q.has_value());
        assert(dcm_neg_q.has_value());
        assert(matrices_nearly_equal(dcm_q->matrix(), dcm_neg_q->matrix()));
    }

    // 6. Round-trip DCM->Quaternion->DCM, at least two cases.
    {
        DCM dcm1 = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value();
        auto roundtrip1 = quaternion_to_dcm(dcm_to_quaternion(dcm1));
        assert(roundtrip1.has_value());
        assert(matrices_nearly_equal(roundtrip1->matrix(), dcm1.matrix()));

        DCM dcm2 = DCM::from_axis_angle(Vector<3>{1.0, 1.0, 1.0}, 0.7).value();
        auto roundtrip2 = quaternion_to_dcm(dcm_to_quaternion(dcm2));
        assert(roundtrip2.has_value());
        assert(matrices_nearly_equal(roundtrip2->matrix(), dcm2.matrix()));
    }

    // 7. Round-trip Quaternion->DCM->Quaternion for a w() >= 0 input.
    {
        Quaternion q = Quaternion(s, s, 0.0, 0.0).normalized().value();
        Quaternion roundtrip = dcm_to_quaternion(quaternion_to_dcm(q).value());
        assert(quaternions_nearly_equal(roundtrip, q));
    }

    // 8. dcm_to_quaternion() canonicalizes a w() < 0 case.
    {
        DCM dcm = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, 2.0 * M_PI - 0.1).value();
        Quaternion q = dcm_to_quaternion(dcm);
        assert(q.w() >= 0.0);
    }

    // 9. rotate() agreement across representations.
    {
        Quaternion q(s, 0.0, 0.0, s);
        DCM dcm = DCM::from_axis_angle(Vector<3>{0.0, 0.0, 1.0}, M_PI / 2.0).value();
        Vector<3> v{1.0, 0.0, 0.0};

        assert(vectors_nearly_equal(quaternion_to_dcm(q).value().rotate(v), q.rotate(v)));
        assert(vectors_nearly_equal(dcm_to_quaternion(dcm).rotate(v), dcm.rotate(v)));
    }

    return 0;
}
