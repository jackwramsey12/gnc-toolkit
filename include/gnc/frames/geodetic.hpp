#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// WGS84 geodetic position: latitude/longitude in radians, altitude in
// meters above the WGS84 reference ellipsoid (not MSL/orthometric height).
// Stores components as-is -- does NOT validate or wrap latitude/longitude
// range. See DD-1.
class GeodeticPosition
{
public:
    // Equator, prime meridian, ellipsoid surface: (0.0, 0.0, 0.0).
    GeodeticPosition();

    static GeodeticPosition zero();

    GeodeticPosition(double lat_rad, double lon_rad, double alt_m);

    double latitude() const;
    double longitude() const;
    double altitude() const;

private:
    double lat_;
    double lon_;
    double alt_;
};

// WGS84 geodetic -> ECEF Cartesian, meters. Total -- always succeeds. See
// DD-3.
gnc::math::Vector<3> geodetic_to_ecef(const GeodeticPosition& g);

// ECEF Cartesian (meters) -> WGS84 geodetic, via Heikkinen's closed-form
// method. Returns std::nullopt iff ecef is within 1e-9 m of the origin
// (0, 0, 0), where latitude/longitude are undefined. See DD-2.
std::optional<GeodeticPosition> ecef_to_geodetic(
    const gnc::math::Vector<3>& ecef);

}  // namespace gnc::frames
