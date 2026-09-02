#include "gnc/guidance/apogee_guidance.hpp"

#include <cmath>

namespace gnc::guidance {

std::optional<GuidanceDecision> decide_apogee_guidance(
    const std::optional<double>& predicted_apogee_m,
    const TrajectoryTarget& target)
{
    if (!predicted_apogee_m.has_value()) {
        return std::nullopt;
    }

    const double predicted = *predicted_apogee_m;
    const double target_altitude = target.altitude();

    if (!std::isfinite(predicted) || !std::isfinite(target_altitude)) {
        return std::nullopt;
    }

    const double margin_m = predicted - target_altitude;
    const GuidanceCommand command =
        (margin_m >= 0.0) ? GuidanceCommand::Deploy : GuidanceCommand::Hold;

    return GuidanceDecision{command, margin_m};
}

}  // namespace gnc::guidance
