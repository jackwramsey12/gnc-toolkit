#include "gnc/control/pid_controller.hpp"

#include <cmath>

namespace gnc::control {

PidController::PidController(double kp, double ki, double kd, double lower, double upper)
    : kp_(kp), ki_(ki), kd_(kd), lower_(lower), upper_(upper)
{
}

std::optional<double> PidController::update(double error, double dt)
{
    if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0.0) {
        return std::nullopt;
    }

    if (!std::isfinite(kp_) || !std::isfinite(ki_) || !std::isfinite(kd_)) {
        return std::nullopt;
    }

    const double tentative_integral = integral_ + error * dt;
    const double derivative = (error - previous_error_) / dt;
    const double unconstrained = kp_ * error + ki_ * tentative_integral + kd_ * derivative;

    const auto limited = limit_actuator(unconstrained, lower_, upper_);
    if (!limited) {
        return std::nullopt;
    }

    const bool freeze_integral =
        (limited->direction == LimitDirection::Upper && error > 0.0) ||
        (limited->direction == LimitDirection::Lower && error < 0.0);

    if (!freeze_integral) {
        integral_ = tentative_integral;
    }

    previous_error_ = error;
    last_direction_ = limited->direction;

    return limited->output;
}

double PidController::integral() const
{
    return integral_;
}

LimitDirection PidController::last_direction() const
{
    return last_direction_;
}

void PidController::reset()
{
    integral_ = 0.0;
    previous_error_ = 0.0;
    last_direction_ = LimitDirection::None;
}

}  // namespace gnc::control
