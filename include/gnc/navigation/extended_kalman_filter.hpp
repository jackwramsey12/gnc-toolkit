#pragma once

#include <functional>
#include <optional>

#include "gnc/math/linalg.hpp"
#include "gnc/math/safe_inverse.hpp"

namespace gnc::navigation {

// Generic Extended Kalman filter core over a fixed-size state vector and
// covariance matrix. Process and measurement models, plus their Jacobians,
// are supplied as std::function callbacks evaluated at the current state
// estimate (unlike the linear KalmanFilter's fixed-matrix callbacks), since
// EKF linearization happens around the current state at each step rather
// than a fixed operating point. A standalone sibling of KalmanFilter, not
// derived from it (see spec DD-2).
template <int StateDim, int MeasDim>
class ExtendedKalmanFilter
{
public:
    ExtendedKalmanFilter(const gnc::math::Vector<StateDim>& initial_state,
                          const gnc::math::Matrix<StateDim, StateDim>& initial_covariance)
        : x_(initial_state), P_(initial_covariance)
    {
    }

    // process_model: nonlinear state transition, x -> f(x)
    // process_jacobian: df/dx evaluated at the given state (StateDim x StateDim)
    // process_noise: returns the process noise covariance Q (StateDim x StateDim)
    // Always succeeds: x_pred = f(x_), F = process_jacobian(x_),
    //                  P_ = F*P_*F^T + Q, x_ = x_pred
    std::optional<bool> predict(
        const std::function<gnc::math::Vector<StateDim>(const gnc::math::Vector<StateDim>&)>& process_model,
        const std::function<gnc::math::Matrix<StateDim, StateDim>(const gnc::math::Vector<StateDim>&)>& process_jacobian,
        const std::function<gnc::math::Matrix<StateDim, StateDim>()>& process_noise)
    {
        const gnc::math::Vector<StateDim> x_pred = process_model(x_);
        const gnc::math::Matrix<StateDim, StateDim> F = process_jacobian(x_);
        const gnc::math::Matrix<StateDim, StateDim> Q = process_noise();

        P_ = F * P_ * F.transpose() + Q;
        x_ = x_pred;

        return true;
    }

    // measurement: the actual measurement vector z (MeasDim)
    // measurement_model: nonlinear observation function, x -> h(x) (MeasDim)
    // measurement_jacobian: dh/dx evaluated at the given state (MeasDim x StateDim)
    // measurement_noise: returns the measurement noise covariance R (MeasDim x MeasDim)
    // Returns std::nullopt (state/covariance left unmodified) if the innovation
    // covariance S = H*P_*H^T + R is not invertible per gnc::math::safe_inverse().
    std::optional<bool> update(
        const gnc::math::Vector<MeasDim>& measurement,
        const std::function<gnc::math::Vector<MeasDim>(const gnc::math::Vector<StateDim>&)>& measurement_model,
        const std::function<gnc::math::Matrix<MeasDim, StateDim>(const gnc::math::Vector<StateDim>&)>& measurement_jacobian,
        const std::function<gnc::math::Matrix<MeasDim, MeasDim>()>& measurement_noise)
    {
        const gnc::math::Matrix<MeasDim, StateDim> H = measurement_jacobian(x_);
        const gnc::math::Matrix<MeasDim, MeasDim> R = measurement_noise();

        const gnc::math::Matrix<MeasDim, MeasDim> S = H * P_ * H.transpose() + R;
        const auto S_inv = gnc::math::safe_inverse(S);
        if (!S_inv) {
            return std::nullopt;
        }

        const gnc::math::Matrix<StateDim, MeasDim> K = P_ * H.transpose() * (*S_inv);
        const gnc::math::Vector<MeasDim> y = measurement - measurement_model(x_);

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
