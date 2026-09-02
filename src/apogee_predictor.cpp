#include "gnc/guidance/apogee_predictor.hpp"

#include <cmath>

namespace gnc::guidance {

namespace {

bool is_finite_vector(const gnc::math::Vector<3>& v)
{
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

}  // namespace

std::optional<double> predict_apogee(
    const gnc::math::Vector<3>& position,
    const gnc::math::Vector<3>& velocity,
    const std::function<double(const gnc::math::Vector<3>&, const gnc::math::Vector<3>&)>& deceleration_model)
{
    if (!is_finite_vector(position) || !is_finite_vector(velocity)) {
        return std::nullopt;
    }

    if (velocity.z() <= 0.0) {
        return std::nullopt;
    }

    const double deceleration = deceleration_model(position, velocity);

    if (!std::isfinite(deceleration) || deceleration <= 0.0) {
        return std::nullopt;
    }

    return position.z() + (velocity.z() * velocity.z()) / (2.0 * deceleration);
}

}  // namespace gnc::guidance
