#include <cassert>
#include <cmath>
#include <limits>
#include <optional>

#include "gnc/guidance/apogee_guidance.hpp"
#include "gnc/guidance/apogee_predictor.hpp"
#include "gnc/guidance/trajectory_target.hpp"

int main()
{
    using gnc::guidance::decide_apogee_guidance;
    using gnc::guidance::GuidanceCommand;
    using gnc::guidance::predict_apogee;
    using gnc::guidance::TrajectoryTarget;
    using gnc::math::Vector;

    const double kNaN = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();

    // 1. Exact equality deploys, zero margin.
    {
        auto result = decide_apogee_guidance(1000.0, TrajectoryTarget::apogee(1000.0));
        assert(result.has_value());
        assert(result->command == GuidanceCommand::Deploy);
        assert(result->margin_m == 0.0);
    }

    // 2. Above target deploys, positive margin.
    {
        auto result = decide_apogee_guidance(1200.0, TrajectoryTarget::apogee(1000.0));
        assert(result.has_value());
        assert(result->command == GuidanceCommand::Deploy);
        assert(result->margin_m == 200.0);
    }

    // 3. Below target holds, negative margin.
    {
        auto result = decide_apogee_guidance(800.0, TrajectoryTarget::apogee(1000.0));
        assert(result.has_value());
        assert(result->command == GuidanceCommand::Hold);
        assert(result->margin_m == -200.0);
    }

    // 4. No valid prediction.
    {
        auto result = decide_apogee_guidance(std::nullopt, TrajectoryTarget::apogee(1000.0));
        assert(!result.has_value());
    }

    // 5. Non-finite prediction.
    {
        const TrajectoryTarget target = TrajectoryTarget::apogee(1000.0);
        assert(!decide_apogee_guidance(kNaN, target).has_value());
        assert(!decide_apogee_guidance(kInf, target).has_value());
    }

    // 6. Non-finite target altitude.
    {
        const TrajectoryTarget nan_target(Vector<3>(0.0, 0.0, kNaN), Vector<3>(0.0, 0.0, 0.0));
        const TrajectoryTarget inf_target(Vector<3>(0.0, 0.0, kInf), Vector<3>(0.0, 0.0, 0.0));
        assert(!decide_apogee_guidance(1000.0, nan_target).has_value());
        assert(!decide_apogee_guidance(1000.0, inf_target).has_value());
    }

    // 7. Target X/Y position and velocity are ignored.
    {
        const TrajectoryTarget target_a(Vector<3>(0.0, 0.0, 1000.0), Vector<3>(0.0, 0.0, 0.0));
        const TrajectoryTarget target_b(Vector<3>(50.0, -30.0, 1000.0), Vector<3>(5.0, 2.0, 10.0));

        auto result_a = decide_apogee_guidance(1200.0, target_a);
        auto result_b = decide_apogee_guidance(1200.0, target_b);

        assert(result_a.has_value());
        assert(result_b.has_value());
        assert(result_a->command == result_b->command);
        assert(result_a->margin_m == result_b->margin_m);
    }

    // 8. End-to-end composition with predict_apogee (ascending state).
    {
        auto gravity_model = [](const Vector<3>&, const Vector<3>&) { return 9.80665; };
        auto predicted = predict_apogee(Vector<3>(0.0, 0.0, 0.0), Vector<3>(0.0, 0.0, 60.0), gravity_model);

        auto result = decide_apogee_guidance(predicted, TrajectoryTarget::apogee(100.0));

        assert(result.has_value());
        assert(result->command == GuidanceCommand::Deploy);
    }

    // 9. End-to-end composition with predict_apogee (non-ascending state).
    {
        auto gravity_model = [](const Vector<3>&, const Vector<3>&) { return 9.80665; };
        auto predicted = predict_apogee(Vector<3>(0.0, 0.0, 0.0), Vector<3>(0.0, 0.0, -5.0), gravity_model);

        auto result = decide_apogee_guidance(predicted, TrajectoryTarget::apogee(100.0));

        assert(!result.has_value());
    }

    return 0;
}
