#include <cassert>
#include <cmath>

#include "gnc/navigation/extended_kalman_filter.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

constexpr double kG = 9.81;
constexpr double kL = 1.0;
constexpr double kDt = 0.05;

gnc::math::Vector<2> pendulum_process_model(const gnc::math::Vector<2>& x)
{
    gnc::math::Vector<2> x_next;
    x_next << x(0) + x(1) * kDt,
              x(1) - (kG / kL) * std::sin(x(0)) * kDt;
    return x_next;
}

gnc::math::Matrix<2, 2> pendulum_process_jacobian(const gnc::math::Vector<2>& x)
{
    gnc::math::Matrix<2, 2> F;
    F << 1.0, kDt,
         -(kG / kL) * std::cos(x(0)) * kDt, 1.0;
    return F;
}

gnc::math::Vector<1> pendulum_measurement_model(const gnc::math::Vector<2>& x)
{
    gnc::math::Vector<1> z;
    z << kL * std::sin(x(0));
    return z;
}

gnc::math::Matrix<1, 2> pendulum_measurement_jacobian(const gnc::math::Vector<2>& x)
{
    gnc::math::Matrix<1, 2> H;
    H << kL * std::cos(x(0)), 0.0;
    return H;
}

}  // namespace

int main()
{
    using gnc::math::Matrix;
    using gnc::math::Vector;
    using gnc::navigation::ExtendedKalmanFilter;

    // 1. Construction round-trip.
    {
        Vector<2> x0;
        x0 << 0.3, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity() * 0.1;

        ExtendedKalmanFilter<2, 1> ekf(x0, P0);

        assert(ekf.state().isApprox(x0));
        assert(ekf.covariance().isApprox(P0));
    }

    // 2. Predict-only, zero process noise, hand-computable Jacobian.
    {
        Vector<2> x0;
        x0 << 0.3, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity() * 0.1;

        ExtendedKalmanFilter<2, 1> ekf(x0, P0);

        Matrix<2, 2> Q = Matrix<2, 2>::Zero();

        auto result = ekf.predict(pendulum_process_model, pendulum_process_jacobian,
                                   [Q] { return Q; });
        assert(result.has_value());
        assert(*result == true);

        Vector<2> expected_x = pendulum_process_model(x0);
        assert(nearly_equal(ekf.state()(0), expected_x(0)));
        assert(nearly_equal(ekf.state()(1), expected_x(1)));

        Matrix<2, 2> F = pendulum_process_jacobian(x0);
        Matrix<2, 2> expected_P = F * P0 * F.transpose();
        assert(nearly_equal(ekf.covariance()(0, 0), expected_P(0, 0)));
        assert(nearly_equal(ekf.covariance()(0, 1), expected_P(0, 1)));
        assert(nearly_equal(ekf.covariance()(1, 0), expected_P(1, 0)));
        assert(nearly_equal(ekf.covariance()(1, 1), expected_P(1, 1)));
    }

    // 3. Update with well-conditioned S, nonlinear measurement.
    {
        Vector<2> x0;
        x0 << 0.3, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity() * 0.1;

        ExtendedKalmanFilter<2, 1> ekf(x0, P0);

        Matrix<1, 1> R;
        R << 0.01;
        Vector<1> z;
        z << kL * std::sin(0.35);

        auto result = ekf.update(z, pendulum_measurement_model, pendulum_measurement_jacobian,
                                  [R] { return R; });
        assert(result.has_value());
        assert(*result == true);

        assert(ekf.state()(0) > 0.3);
        assert(ekf.state()(0) <= 0.35);
    }

    // 4. Update with singular S.
    {
        Vector<2> x0;
        x0 << 0.3, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity() * 0.1;

        ExtendedKalmanFilter<2, 1> ekf(x0, P0);

        Matrix<1, 2> H_zero = Matrix<1, 2>::Zero();
        Matrix<1, 1> R_zero = Matrix<1, 1>::Zero();
        Vector<1> z;
        z << kL * std::sin(0.35);

        Vector<2> x_before = ekf.state();
        Matrix<2, 2> P_before = ekf.covariance();

        auto result = ekf.update(
            z, pendulum_measurement_model,
            [H_zero](const Vector<2>&) { return H_zero; },
            [R_zero] { return R_zero; });
        assert(!result.has_value());

        assert(ekf.state()(0) == x_before(0));
        assert(ekf.state()(1) == x_before(1));
        assert(ekf.covariance()(0, 0) == P_before(0, 0));
        assert(ekf.covariance()(0, 1) == P_before(0, 1));
        assert(ekf.covariance()(1, 0) == P_before(1, 0));
        assert(ekf.covariance()(1, 1) == P_before(1, 1));
    }

    // 5. Jacobian evaluated at current state, not a stale/default one.
    {
        Vector<2> x0;
        x0 << 0.42, -0.17;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity() * 0.1;

        ExtendedKalmanFilter<2, 1> ekf(x0, P0);

        Vector<2> captured_process_input = Vector<2>::Zero();
        auto process_jacobian = [&captured_process_input](const Vector<2>& x) {
            captured_process_input = x;
            return pendulum_process_jacobian(x);
        };

        Matrix<2, 2> Q = Matrix<2, 2>::Zero();
        auto predict_result = ekf.predict(pendulum_process_model, process_jacobian,
                                           [Q] { return Q; });
        assert(predict_result.has_value());
        assert(captured_process_input(0) == x0(0));
        assert(captured_process_input(1) == x0(1));

        Vector<2> state_before_update = ekf.state();
        Vector<2> captured_measurement_input = Vector<2>::Zero();
        auto measurement_jacobian = [&captured_measurement_input](const Vector<2>& x) {
            captured_measurement_input = x;
            return pendulum_measurement_jacobian(x);
        };

        Matrix<1, 1> R;
        R << 0.01;
        Vector<1> z;
        z << kL * std::sin(0.35);

        auto update_result = ekf.update(z, pendulum_measurement_model, measurement_jacobian,
                                         [R] { return R; });
        assert(update_result.has_value());
        assert(captured_measurement_input(0) == state_before_update(0));
        assert(captured_measurement_input(1) == state_before_update(1));
    }

    // 6. Multi-step convergence (pendulum tracking).
    {
        constexpr double offsets[10] = {
            0.02, -0.015, 0.03, -0.025, 0.01, -0.01, 0.015, -0.02, 0.005, -0.005
        };
        constexpr int num_steps = 100;

        Vector<2> x0;
        x0 << 0.1, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity() * 0.1;

        ExtendedKalmanFilter<2, 1> ekf(x0, P0);

        Matrix<2, 2> Q = Matrix<2, 2>::Zero();
        Q(0, 0) = 1e-6;
        Q(1, 1) = 1e-6;

        Matrix<1, 1> R;
        R << 0.0004;

        double theta_true = 0.3;
        double theta_dot_true = 0.0;
        double last_errors[20] = {};

        for (int step = 0; step < num_steps; ++step) {
            double theta_next = theta_true + theta_dot_true * kDt;
            double theta_dot_next = theta_dot_true - (kG / kL) * std::sin(theta_true) * kDt;
            theta_true = theta_next;
            theta_dot_true = theta_dot_next;

            auto predict_result = ekf.predict(pendulum_process_model, pendulum_process_jacobian,
                                               [Q] { return Q; });
            assert(predict_result.has_value());
            assert(*predict_result == true);

            Vector<1> z;
            z << kL * std::sin(theta_true) + offsets[step % 10];

            auto update_result = ekf.update(z, pendulum_measurement_model,
                                             pendulum_measurement_jacobian, [R] { return R; });
            assert(update_result.has_value());
            assert(*update_result == true);

            double error = std::fabs(ekf.state()(0) - theta_true);
            if (step >= num_steps - 20) {
                last_errors[step - (num_steps - 20)] = error;
            }
        }

        for (double error : last_errors) {
            assert(error < 0.05);
        }
    }

    // 7. Dimension-parameter independence — <3, 1> pendulum-plus-bias state.
    //    Distinct from the <2, 1> shape used in tests 1-6, demonstrating the
    //    template isn't hard-coded to one dimension pair.
    {
        constexpr double offsets[10] = {
            0.02, -0.015, 0.03, -0.025, 0.01, -0.01, 0.015, -0.02, 0.005, -0.005
        };
        constexpr int num_steps = 100;

        // State: [theta, theta_dot, bias]. bias is a constant offset added
        // to the horizontal-displacement measurement (process model leaves
        // it unchanged; measurement model adds it in).
        auto process_model = [](const Vector<3>& x) {
            Vector<3> x_next;
            x_next << x(0) + x(1) * kDt,
                      x(1) - (kG / kL) * std::sin(x(0)) * kDt,
                      x(2);
            return x_next;
        };
        auto process_jacobian = [](const Vector<3>& x) {
            Matrix<3, 3> F = Matrix<3, 3>::Zero();
            F << 1.0, kDt, 0.0,
                 -(kG / kL) * std::cos(x(0)) * kDt, 1.0, 0.0,
                 0.0, 0.0, 1.0;
            return F;
        };
        auto measurement_model = [](const Vector<3>& x) {
            Vector<1> z;
            z << kL * std::sin(x(0)) + x(2);
            return z;
        };
        auto measurement_jacobian = [](const Vector<3>& x) {
            Matrix<1, 3> H;
            H << kL * std::cos(x(0)), 0.0, 1.0;
            return H;
        };

        Vector<3> x0;
        x0 << 0.1, 0.0, 0.0;
        Matrix<3, 3> P0 = Matrix<3, 3>::Identity() * 0.1;

        ExtendedKalmanFilter<3, 1> ekf(x0, P0);

        Matrix<3, 3> Q = Matrix<3, 3>::Zero();
        Q(0, 0) = 1e-6;
        Q(1, 1) = 1e-6;
        Q(2, 2) = 1e-9;

        Matrix<1, 1> R;
        R << 0.0004;

        double theta_true = 0.3;
        double theta_dot_true = 0.0;
        constexpr double kBiasTrue = 0.0;
        double last_errors[20] = {};

        for (int step = 0; step < num_steps; ++step) {
            double theta_next = theta_true + theta_dot_true * kDt;
            double theta_dot_next = theta_dot_true - (kG / kL) * std::sin(theta_true) * kDt;
            theta_true = theta_next;
            theta_dot_true = theta_dot_next;

            auto predict_result = ekf.predict(process_model, process_jacobian, [Q] { return Q; });
            assert(predict_result.has_value());
            assert(*predict_result == true);

            Vector<1> z;
            z << kL * std::sin(theta_true) + kBiasTrue + offsets[step % 10];

            auto update_result =
                ekf.update(z, measurement_model, measurement_jacobian, [R] { return R; });
            assert(update_result.has_value());
            assert(*update_result == true);

            double error = std::fabs(ekf.state()(0) - theta_true);
            if (step >= num_steps - 20) {
                last_errors[step - (num_steps - 20)] = error;
            }
        }

        for (double error : last_errors) {
            assert(error < 0.05);
        }
    }

    return 0;
}
