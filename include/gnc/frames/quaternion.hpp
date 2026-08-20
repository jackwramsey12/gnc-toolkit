#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Unit-quaternion attitude representation using scalar-first [w, x, y, z]
// component order and Hamilton multiplication. Represents a passive
// (frame-to-frame coordinate) rotation per epic-05 EDD-3: for a Quaternion
// describing the transform from frame A to frame B, rotate() maps a
// vector's coordinates from A into B. See DD-5/DD-6 for the exact
// rotate()/compose() formulas and ordering convention.
class Quaternion
{
public:
    // Identity: w=1, x=0, y=0, z=0.
    Quaternion();

    // Stores the given components as-is -- does NOT normalize.
    Quaternion(double w, double x, double y, double z);

    static Quaternion identity();

    double w() const;
    double x() const;
    double y() const;
    double z() const;

    // Returns a new unit-norm Quaternion with the same orientation, or
    // std::nullopt if this quaternion's magnitude is below 1e-9 (DD-3).
    // Does not mutate *this.
    std::optional<Quaternion> normalized() const;

    // Returns (w, -x, -y, -z). Always succeeds.
    Quaternion conjugate() const;

    // Hamilton product q_this (x) q_other, in that left-to-right order.
    // If *this is the transform A->B and other is B->C, returns A->C.
    // See DD-6 -- this is the opposite order from DCM's matrix-multiply
    // composition (EDD-2).
    Quaternion compose(const Quaternion& other) const;

    // Passive rotation: maps v's coordinates from the old frame into the
    // new frame this Quaternion represents the transform to. Computed as
    // v_new = conjugate(q) (x) [0, v] (x) q via the Hamilton product,
    // discarding the (zero) scalar part of the result. See DD-5.
    gnc::math::Vector<3> rotate(const gnc::math::Vector<3>& v) const;

private:
    explicit Quaternion(const Eigen::Quaterniond& q);

    Eigen::Quaterniond q_;
};

}  // namespace gnc::frames
