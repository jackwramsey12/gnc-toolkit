#pragma once

#include <functional>
#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::guidance {

// Predicts apogee altitude for a coasting, unpowered, ballistic (no-drag)
// vehicle from its current 3D position and velocity, using a pluggable
// deceleration model (see EDD-1, DD-1). v1 callers supply a gravity-only
// model; a future drag-aware model plugs into this same callback signature
// without any change to this function or its tests (EDD-4).
//
// deceleration_model(position, velocity) must return a positive scalar
// deceleration magnitude (e.g. gravity's magnitude, ~9.80665 for Earth sea
// level) opposing vertical motion. Only the Z components of position and
// velocity participate in the calculation (see DD-5); X and Y are accepted
// (per EDD-2's vector-based state) and checked for finiteness, but
// otherwise unused, since horizontal motion does not affect apogee
// altitude in no-drag ballistic flight.
//
// Returns std::nullopt (never a nonsensical value) if:
//   - any component of position or velocity is non-finite (see DD-4)
//   - velocity.z() <= 0 -- the vehicle is not ascending (see DD-3)
//   - deceleration_model(position, velocity) returns a non-finite value
//     (see DD-4)
//   - deceleration_model(position, velocity) returns a value <= 0.0
//     (see DD-4)
//
// Otherwise, returns:
//   position.z() + (velocity.z() * velocity.z()) / (2.0 * deceleration)
std::optional<double> predict_apogee(
    const gnc::math::Vector<3>& position,
    const gnc::math::Vector<3>& velocity,
    const std::function<double(const gnc::math::Vector<3>&, const gnc::math::Vector<3>&)>& deceleration_model);

}  // namespace gnc::guidance
