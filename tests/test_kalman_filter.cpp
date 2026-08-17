#include <cassert>
#include <cmath>

#include "gnc/navigation/kalman_filter.hpp"

namespace {

bool nearly_equal(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
    using gnc::math::Matrix;
    using gnc::math::Vector;
    using gnc::navigation::KalmanFilter;

    // 1. Construction round-trip.
    {
        Vector<2> x0;
        x0 << 1.0, 2.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity();

        KalmanFilter<2, 1> kf(x0, P0);

        assert(kf.state().isApprox(x0));
        assert(kf.covariance().isApprox(P0));
    }

    // 2. Predict-only, zero process noise.
    {
        Vector<2> x0;
        x0 << 0.0, 1.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity();

        KalmanFilter<2, 1> kf(x0, P0);

        Matrix<2, 2> F;
        F << 1.0, 1.0,
             0.0, 1.0;
        Matrix<2, 2> Q = Matrix<2, 2>::Zero();

        auto result = kf.predict([F] { return F; }, [Q] { return Q; });
        assert(result.has_value());
        assert(*result == true);

        assert(nearly_equal(kf.state()(0), 1.0));
        assert(nearly_equal(kf.state()(1), 1.0));

        Matrix<2, 2> expected_P = F * P0 * F.transpose();
        assert(nearly_equal(kf.covariance()(0, 0), expected_P(0, 0)));
        assert(nearly_equal(kf.covariance()(0, 1), expected_P(0, 1)));
        assert(nearly_equal(kf.covariance()(1, 0), expected_P(1, 0)));
        assert(nearly_equal(kf.covariance()(1, 1), expected_P(1, 1)));
    }

    // 3. Update with well-conditioned S.
    {
        Vector<2> x0;
        x0 << 0.0, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity();

        KalmanFilter<2, 1> kf(x0, P0);

        Matrix<1, 2> H;
        H << 1.0, 0.0;
        Matrix<1, 1> R;
        R << 0.1;
        Vector<1> z;
        z << 5.0;

        auto result = kf.update(z, [H] { return H; }, [R] { return R; });
        assert(result.has_value());
        assert(*result == true);

        assert(kf.state()(0) > 0.0);
        assert(kf.state()(0) <= 5.0);
    }

    // 4. Update with singular S — degenerate <1,1> instantiation
    //    (distinct from the <2,1> shape used elsewhere) demonstrates the
    //    template isn't hard-coded to one dimension pair.
    {
        Vector<1> x0;
        x0 << 0.0;
        Matrix<1, 1> P0 = Matrix<1, 1>::Identity();

        KalmanFilter<1, 1> kf(x0, P0);

        Matrix<1, 1> H = Matrix<1, 1>::Zero();
        Matrix<1, 1> R = Matrix<1, 1>::Zero();
        Vector<1> z;
        z << 5.0;

        Vector<1> x_before = kf.state();
        Matrix<1, 1> P_before = kf.covariance();

        auto result = kf.update(z, [H] { return H; }, [R] { return R; });
        assert(!result.has_value());

        assert(kf.state()(0) == x_before(0));
        assert(kf.covariance()(0, 0) == P_before(0, 0));
    }

    // 5. Multi-step convergence — constant-velocity 1D tracking.
    {
        // Fixed, pre-computed, deterministic measurement-noise offsets
        // (no RNG), cycled across the 50-step run.
        constexpr double offsets[10] = {
            0.20, -0.15, 0.30, -0.25, 0.10, -0.10, 0.15, -0.20, 0.05, -0.05
        };
        constexpr double dt = 1.0;
        constexpr double true_velocity = 2.0;
        constexpr int num_steps = 50;

        Vector<2> x0;
        x0 << 0.0, 0.0;
        Matrix<2, 2> P0 = Matrix<2, 2>::Identity();

        KalmanFilter<2, 1> kf(x0, P0);

        Matrix<2, 2> F;
        F << 1.0, dt,
             0.0, 1.0;
        Matrix<2, 2> Q = Matrix<2, 2>::Zero();
        Q(0, 0) = 0.01;
        Q(1, 1) = 0.01;

        Matrix<1, 2> H;
        H << 1.0, 0.0;
        Matrix<1, 1> R;
        R << 0.25;

        double true_position = 0.0;
        double last_errors[10] = {};

        for (int step = 0; step < num_steps; ++step) {
            true_position += true_velocity * dt;

            auto predict_result = kf.predict([F] { return F; }, [Q] { return Q; });
            assert(predict_result.has_value());
            assert(*predict_result == true);

            Vector<1> z;
            z << true_position + offsets[step % 10];

            auto update_result = kf.update(z, [H] { return H; }, [R] { return R; });
            assert(update_result.has_value());
            assert(*update_result == true);

            double error = std::fabs(kf.state()(0) - true_position);
            if (step >= num_steps - 10) {
                last_errors[step - (num_steps - 10)] = error;
            }
        }

        for (double error : last_errors) {
            assert(error < 0.5);
        }
    }

    return 0;
}
