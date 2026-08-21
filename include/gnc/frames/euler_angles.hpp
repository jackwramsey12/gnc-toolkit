#pragma once

namespace gnc::frames {

// 3-2-1 (yaw-pitch-roll) aerospace Euler angle attitude representation, in
// radians, per epic-05 EDD-4. Represents the same passive (frame-to-frame
// coordinate) rotation convention as Quaternion/DCM per EDD-3: applying the
// intrinsic sequence "rotate by yaw about Z, then by pitch about the new Y,
// then by roll about the new X" maps a vector's coordinates from the old
// frame into the new frame. See euler_conversions.hpp for conversion to/from
// Quaternion and DCM.
class EulerAngles
{
public:
    // Zero rotation: yaw = pitch = roll = 0.0.
    EulerAngles();

    // Stores the given angles (radians) as-is -- does NOT wrap or validate.
    EulerAngles(double yaw_rad, double pitch_rad, double roll_rad);

    static EulerAngles zero();

    double yaw() const;
    double pitch() const;
    double roll() const;

private:
    double yaw_;
    double pitch_;
    double roll_;
};

}  // namespace gnc::frames
