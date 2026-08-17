#pragma once

#include <functional>
#include <optional>

#include "gnc/math/linalg.hpp"
#include "gnc/math/safe_inverse.hpp"

namespace gnc::navigation {

// Generic linear Kalman filter core over a fixed-size state vector and
// covariance matrix. Process and measurement models are supplied as
// std::function callbacks (rather than template parameters or a virtual
// base class) so that the Extended Kalman Filter (spec 2) can share this
// same predict()/update() interface shape while linearizing nonlinear
// models into the same F/H matrix arguments.
template <int StateDim, int MeasDim>
class KalmanFilter
{
public:
    KalmanFilter(const gnc::math::Vector<StateDim>& initial_state,
                 const gnc::math::Matrix<StateDim, StateDim>& initial_covariance)
        : x_(initial_state), P_(initial_covariance)
    {
    }

    // process_model: returns the state-transition matrix F (StateDim x StateDim)
    // process_noise: returns the process noise covariance Q (StateDim x StateDim)
    // Always succeeds: x = F*x, P = F*P*F^T + Q
    std::optional<bool> predict(
        const std::function<gnc::math::Matrix<StateDim, StateDim>()>& process_model,
        const std::function<gnc::math::Matrix<StateDim, StateDim>()>& process_noise)
    {
        const gnc::math::Matrix<StateDim, StateDim> F = process_model();
        const gnc::math::Matrix<StateDim, StateDim> Q = process_noise();

        x_ = F * x_;
        P_ = F * P_ * F.transpose() + Q;

        return true;
    }

    // measurement: the actual measurement vector z (MeasDim)
    // measurement_model: returns the observation matrix H (MeasDim x StateDim)
    // measurement_noise: returns the measurement noise covariance R (MeasDim x MeasDim)
    // Returns std::nullopt (state/covariance left unmodified) if the innovation
    // covariance S = H*P*H^T + R is not invertible per gnc::math::safe_inverse().
    std::optional<bool> update(
        const gnc::math::Vector<MeasDim>& measurement,
        const std::function<gnc::math::Matrix<MeasDim, StateDim>()>& measurement_model,
        const std::function<gnc::math::Matrix<MeasDim, MeasDim>()>& measurement_noise)
    {
        const gnc::math::Matrix<MeasDim, StateDim> H = measurement_model();
        const gnc::math::Matrix<MeasDim, MeasDim> R = measurement_noise();

        const gnc::math::Matrix<MeasDim, MeasDim> S = H * P_ * H.transpose() + R;
        const auto S_inv = gnc::math::safe_inverse(S);
        if (!S_inv) {
            return std::nullopt;
        }

        const gnc::math::Matrix<StateDim, MeasDim> K = P_ * H.transpose() * (*S_inv);
        const gnc::math::Vector<MeasDim> y = measurement - H * x_;

        x_ = x_ + K * y;
        P_ = (gnc::math::Matrix<StateDim, StateDim>::Identity() - K * H) * P_;

        return true;
    }

    const gnc::math::Vector<StateDim>& state() const
    {
        return x_;
    }

    const gnc::math::Matrix<StateDim, StateDim>& covariance() const
    {
        return P_;
    }

private:
    gnc::math::Vector<StateDim> x_;
    gnc::math::Matrix<StateDim, StateDim> P_;
};

}  // namespace gnc::navigation
