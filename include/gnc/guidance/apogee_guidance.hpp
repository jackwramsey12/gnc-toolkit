#pragma once

#include <optional>

#include "gnc/guidance/trajectory_target.hpp"

namespace gnc::guidance {

// Deploy/hold command produced by comparing a predicted apogee altitude
// against a TrajectoryTarget's altitude. See DD-1, DD-3.
enum class GuidanceCommand
{
    Deploy,
    Hold
};

// command and the signed altitude margin (predicted - target) that produced
// it. A non-negative margin always corresponds to Deploy; a negative margin
// always corresponds to Hold. See DD-1, DD-3.
struct GuidanceDecision
{
    GuidanceCommand command;
    double margin_m;
};

// Compares a predicted apogee altitude (e.g. from predict_apogee, spec 2)
// against target's altitude component (TrajectoryTarget::altitude(), spec
// 1) and produces a deploy/hold command with its margin. Only target's
// altitude is read; target's velocity and X/Y position are not consulted
// (per EDD-5, this epic's guidance decision only ever reads target
// altitude).
//
// Returns std::nullopt (never a nonsensical command) if:
//   - predicted_apogee_m is std::nullopt -- no valid prediction (see DD-5)
//   - predicted_apogee_m holds a non-finite value (see DD-5)
//   - target.altitude() is non-finite (see DD-5)
//
// Otherwise, returns a GuidanceDecision with:
//   margin_m = *predicted_apogee_m - target.altitude()
//   command  = GuidanceCommand::Deploy if margin_m >= 0.0, else Hold
std::optional<GuidanceDecision> decide_apogee_guidance(
    const std::optional<double>& predicted_apogee_m,
    const TrajectoryTarget& target);

}  // namespace gnc::guidance
