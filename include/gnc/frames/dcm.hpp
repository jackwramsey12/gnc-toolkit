#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Direction-cosine-matrix attitude representation over
// gnc::math::Matrix<3,3>. Represents a passive (frame-to-frame coordinate)
// rotation per epic-05 EDD-3: for a DCM describing the transform from
// frame A to frame B, rotate() maps a vector's coordinates from A into B.
// Every DCM that exists is orthonormal by construction -- see DD-1.
class DCM
{
public:
    // Identity: 3x3 identity matrix.
    DCM();

    static DCM identity();

    // Validates m via is_orthonormal(1e-9) before constructing; returns
    // std::nullopt if m fails the check (DD-1).
    static std::optional<DCM> from_matrix(const gnc::math::Matrix<3, 3>& m);

    // Normalizes axis internally. Returns std::nullopt if
    // axis.norm() < 1e-9. Produces the passive-convention DCM for a
    // right-hand-rule rotation of angle_rad about axis (DD-2).
    static std::optional<DCM> from_axis_angle(
        const gnc::math::Vector<3>& axis,
        double angle_rad);

    // True iff ||m^T m - I||_F <= tol and |det(m) - 1| <= tol (DD-5).
    bool is_orthonormal(double tol = 1e-9) const;

    // If *this is the transform A->B and other is B->C, returns A->C,
    // computed as other.matrix() * this->matrix() (EDD-2's R_ac = R_bc *
    // R_ab). See DD-3.
    DCM compose(const DCM& other) const;

    // Passive rotation: v_new = matrix() * v. See DD-3.
    gnc::math::Vector<3> rotate(const gnc::math::Vector<3>& v) const;

    // If *this is the transform A->B, returns the transform B->A, computed
    // as the transpose. Cannot fail -- see DD-6.
    DCM inverse() const;

    // Returns the underlying rotation matrix (DD-4).
    gnc::math::Matrix<3, 3> matrix() const;

private:
    explicit DCM(const gnc::math::Matrix<3, 3>& m);

    gnc::math::Matrix<3, 3> m_;
};

}  // namespace gnc::frames
