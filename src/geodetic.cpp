#include "gnc/frames/geodetic.hpp"

#include <cmath>

namespace gnc::frames {

namespace {

constexpr double kA = 6378137.0;                      // semi-major axis, meters
constexpr double kF = 1.0 / 298.257223563;            // flattening
constexpr double kB = kA * (1.0 - kF);                // semi-minor axis
constexpr double kE2 = kF * (2.0 - kF);               // first eccentricity squared
constexpr double kEp2 = (kA * kA - kB * kB) / (kB * kB);  // second eccentricity squared

}  // namespace

GeodeticPosition::GeodeticPosition() : lat_(0.0), lon_(0.0), alt_(0.0)
{
}

GeodeticPosition::GeodeticPosition(double lat_rad, double lon_rad, double alt_m)
    : lat_(lat_rad), lon_(lon_rad), alt_(alt_m)
{
}

GeodeticPosition GeodeticPosition::zero()
{
    return GeodeticPosition();
}

double GeodeticPosition::latitude() const
{
    return lat_;
}

double GeodeticPosition::longitude() const
{
    return lon_;
}

double GeodeticPosition::altitude() const
{
    return alt_;
}

gnc::math::Vector<3> geodetic_to_ecef(const GeodeticPosition& g)
{
    double sin_lat = std::sin(g.latitude());
    double cos_lat = std::cos(g.latitude());
    double n = kA / std::sqrt(1.0 - kE2 * sin_lat * sin_lat);

    double x = (n + g.altitude()) * cos_lat * std::cos(g.longitude());
    double y = (n + g.altitude()) * cos_lat * std::sin(g.longitude());
    double z = (n * (1.0 - kE2) + g.altitude()) * sin_lat;

    return gnc::math::Vector<3>(x, y, z);
}

std::optional<GeodeticPosition> ecef_to_geodetic(const gnc::math::Vector<3>& ecef)
{
    if (ecef.norm() < 1e-9) {
        return std::nullopt;
    }

    // Heikkinen's closed-form ECEF->geodetic method; variable names below
    // (f, g, c, s, p, q, u, v, r0, z0) follow the algorithm's own notation.
    double x = ecef(0);
    double y = ecef(1);
    double z = ecef(2);

    double r2 = x * x + y * y;
    double r = std::sqrt(r2);
    double f = 54.0 * kB * kB * z * z;
    double g = r2 + (1.0 - kE2) * z * z - kE2 * (kA * kA - kB * kB);
    double c = (kE2 * kE2 * f * r2) / (g * g * g);
    double s = std::cbrt(1.0 + c + std::sqrt(c * c + 2.0 * c));
    double p_term = s + 1.0 / s + 1.0;
    double p = f / (3.0 * p_term * p_term * g * g);
    double q = std::sqrt(1.0 + 2.0 * kE2 * kE2 * p);
    double r0 = -(p * kE2 * r) / (1.0 + q) +
                std::sqrt(0.5 * kA * kA * (1.0 + 1.0 / q) -
                           p * (1.0 - kE2) * z * z / (q * (1.0 + q)) - 0.5 * p * r2);
    double u = std::sqrt((r - kE2 * r0) * (r - kE2 * r0) + z * z);
    double v = std::sqrt((r - kE2 * r0) * (r - kE2 * r0) + (1.0 - kE2) * z * z);
    double z0 = kB * kB * z / (kA * v);
    double alt = u * (1.0 - kB * kB / (kA * v));
    double lat = std::atan2(z + kEp2 * z0, r);
    double lon = std::atan2(y, x);

    return GeodeticPosition(lat, lon, alt);
}

}  // namespace gnc::frames
