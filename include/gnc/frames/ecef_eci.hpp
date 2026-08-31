#pragma once

#include "gnc/frames/dcm.hpp"
#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Earth's mean rotation rate, radians/second, per epic-05 EDD-7. See DD-3.
inline constexpr double kEarthRotationRateRadPerSec = 7.2921150e-5;

// Relates ECEF to a simplified Earth-Centered-Inertial (ECI) frame, aligned
// with ECEF at elapsed_s == 0 and related to it purely by Earth's mean
// rotation rate about the Z-axis (EDD-7) -- no precession, nutation, polar
// motion, or UT1-UTC correction. Wraps the passive ECEF->ECI DCM (DD-1).
// ECEF and ECI share the same origin in this model, so this type is pure
// rotation only -- no position/free-vector split (DD-2).
class EcefEciFrame
{
public:
    // elapsed_s == 0: ECI aligned with ECEF (identity rotation). See DD-4.
    EcefEciFrame();

    static EcefEciFrame identity();

    // elapsed_s: seconds elapsed since the reference epoch (elapsed_s == 0,
    // where ECI is defined to align with ECEF, per EDD-7). May be negative
    // (time before the epoch) or any magnitude; always succeeds (DD-1).
    explicit EcefEciFrame(double elapsed_s);

    // ECEF-frame vector -> ECI-frame vector. See DD-1, DD-2.
    gnc::math::Vector<3> rotate_to_eci(
        const gnc::math::Vector<3>& v_ecef) const;

    // ECI-frame vector -> ECEF-frame vector, via dcm().inverse(). See DD-2.
    gnc::math::Vector<3> rotate_to_ecef(
        const gnc::math::Vector<3>& v_eci) const;

    // Underlying ECEF->ECI DCM, for composing with NedEcefFrame::dcm()
    // (spec 6) per EDD-2.
    DCM dcm() const;

    // elapsed_s as given to the constructor.
    double elapsed_seconds() const;

private:
    double elapsed_s_;
    DCM ecef_to_eci_;
};

}  // namespace gnc::frames
