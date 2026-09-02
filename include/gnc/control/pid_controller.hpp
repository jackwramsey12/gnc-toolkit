#pragma once

#include <optional>

#include "gnc/control/actuator_limit.hpp"

namespace gnc::control {

// Stateful proportional-integral-derivative controller producing a
// saturation-bounded control output. Gains and actuator bounds are fixed
// at construction (see DD-2) and stored exactly as given -- not validated
// there; a degenerate gain, bound, or per-call input is instead caught by
// update() each call (see DD-4).
//
// Integral anti-windup uses conditional integration informed by spec 1's
// gnc::control::limit_actuator: whenever a call's unconstrained output
// saturates in the direction error would push it further into saturation,
// that call's integral accumulation is frozen rather than committed (see
// DD-3).
class PidController
{
public:
    PidController(double kp, double ki, double kd, double lower, double upper);

    // Advances the controller by one step given the current error and the
    // elapsed time dt since the previous step, and returns the
    // saturation-bounded control output.
    //
    // Returns std::nullopt (all internal state left unmodified) if:
    //   - error or dt is non-finite (see DD-4)
    //   - dt <= 0.0 (see DD-4)
    //   - kp, ki, or kd (as stored at construction) is non-finite (see DD-4)
    //   - limit_actuator(unconstrained_output, lower, upper) itself
    //     returns std::nullopt, e.g. inverted bounds (see DD-4, spec 1 DD-3)
    //
    // Otherwise: computes a tentative integral accumulation and the
    // unconstrained P+I+D output (derivative on error, see DD-7, DD-8),
    // passes it through limit_actuator, and:
    //   - commits the tentative integral accumulation unless doing so
    //     would be conditional-integration-frozen per DD-3
    //   - always updates the internal previous error and last_direction()
    // then returns the bounded output.
    std::optional<double> update(double error, double dt);

    // Current integral accumulator value. 0.0 at construction and after
    // reset(). See DD-5.
    double integral() const;

    // Constraint direction from the most recent successful update() call,
    // or LimitDirection::None before the first successful call or after
    // reset(). See DD-5.
    LimitDirection last_direction() const;

    // Clears the integral accumulator, internal previous error, and
    // last_direction() back to construction defaults. kp, ki, kd, lower,
    // and upper are unchanged. See DD-6.
    void reset();

private:
    double kp_;
    double ki_;
    double kd_;
    double lower_;
    double upper_;

    double integral_ = 0.0;
    double previous_error_ = 0.0;
    LimitDirection last_direction_ = LimitDirection::None;
};

}  // namespace gnc::control
