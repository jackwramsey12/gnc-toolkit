# NED ↔ ECEF (WGS84 geodetic) transform

Status: Approved

## Problem

`gnc::frames` has `DCM` (spec 2) and `BodyNedAttitude` (spec 5), but no way
to relate the local NED tangent-plane frame to Earth-Centered-Earth-Fixed
(ECEF) coordinates. This is spec 6 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
which depends only on spec 2 (`Status: Approved`, including the
`DCM::inverse()` amendment from spec 5 planning). It delivers exactly what
epic-05's scope boundary lists for this spec: "NED↔ECEF transform,
including geodetic lat/lon/altitude ↔ ECEF Cartesian conversion at a chosen
reference point, using WGS84" (EDD-6).

Unlike Body↔NED (spec 5), where both frames share the vehicle's origin and
the transform is pure rotation, NED and ECEF have *different* origins: NED's
origin is a chosen point on Earth's surface (e.g. a launch site), while
ECEF's origin is Earth's center. This spec therefore covers two related but
distinct deliverables, per the epic's own wording:

1. Stateless WGS84 geodetic (latitude, longitude, altitude) ↔ ECEF Cartesian
   position conversion — no reference point, no rotation state.
2. A `NedEcefFrame` type anchored at a chosen reference point, providing
   both free-vector rotation (for velocity/acceleration-type quantities,
   which have no origin) and absolute-position conversion (for GPS-fix-style
   ECEF points, which do) between local NED and ECEF.

Drift check: scope aligns with parent epic. No drift detected.

This spec produces two header/impl/test units (`geodetic.hpp`/`.cpp`/test
and `ned_ecef.hpp`/`.cpp`/test) rather than one, per explicit user choice
during spec planning: the two pieces are tightly coupled (`NedEcefFrame`
directly consumes `GeodeticPosition`/`geodetic_to_ecef`) and the epic
already frames them as a single row/spec: splitting into two separate epic
specs would force renumbering spec 7 (which depends on "Spec 6" as a whole)
for no real benefit.

## Design Decisions

### DD-1: `GeodeticPosition` is a dedicated type; unvalidated storage; altitude is WGS84 ellipsoidal height

**Choice:** `GeodeticPosition(double lat_rad, double lon_rad, double alt_m)`
stores latitude and longitude in radians and altitude in meters as given —
no wrapping, clamping, or range validation. `altitude()` is height above the
WGS84 reference ellipsoid, **not** mean-sea-level/orthometric height (no
geoid model is part of this toolkit — EDD-6 already restricts this epic to
WGS84 only, with no geoid/datum handling).

**Why:** Per the user's explicit choice during spec planning. Mirrors
`EulerAngles` (spec 4 DD-1): "stores as-is — does NOT wrap or validate,"
giving lat/lon/alt order and units self-documenting type-system protection
(vs. raw `double`/`Vector<3>` parameters, where a caller could transpose
lat/lon with no compiler help) without inventing a new validation policy
this epic hasn't otherwise established. WGS84 ellipsoidal height (vs. MSL)
must be stated explicitly since the two differ by tens of meters in
practice and this is a common real-world source of confusion.

**Alternatives rejected:** Raw `double lat_rad, double lon_rad, double
alt_m` parameters throughout — rejected by explicit user choice; loses the
self-documenting protection `EulerAngles`/`BodyNedAttitude` already
established as this epic's convention for multi-component physical
quantities.

### DD-2: `ecef_to_geodetic()` uses Heikkinen's closed-form method; `std::optional`, degenerate only at the ECEF origin

**Choice:** `std::optional<GeodeticPosition> ecef_to_geodetic(const
gnc::math::Vector<3>& ecef)` implements Heikkinen's non-iterative closed-form
ECEF→geodetic algorithm (see Technical Approach for the exact formula).
Returns `std::nullopt` iff `ecef.norm() < 1e-9` — i.e. only when `ecef` is
(within floating-point tolerance of) the exact origin `(0, 0, 0)`, the one
point where latitude and longitude are mathematically undefined.

**Why:** Resolves the epic's explicit open question ("Whether the WGS84
geodetic ↔ ECEF conversion uses a closed-form or iterative algorithm is left
to Spec 6 to decide") per the user's explicit choice. Closed-form is
deterministic and needs no convergence-tolerance or max-iteration-count
decision, and Heikkinen's method (unlike the classic Bowring iteration) is
exact, not an approximation. Using `atan2(Z + e'²·z₀, r)` for latitude
(rather than `atan((Z + e'²·z₀)/r)`) keeps the formula well-defined at the
poles (`r = 0`), so the only genuine singularity left is the coordinate
origin itself — consistent with EDD-5's `std::optional` policy for
degenerate cases and with `DCM`/`Quaternion`'s existing `1e-9`
near-zero-magnitude threshold (spec 1 DD-3, spec 2 DD-2).

**Alternatives rejected:** Iterative Newton/fixed-point latitude refinement
— rejected by explicit user choice; adds a convergence-tolerance and
iteration-count decision with no accuracy benefit over the closed form.

### DD-3: `geodetic_to_ecef()` is total — never fails, plain `Vector<3>` return

**Choice:** `gnc::math::Vector<3> geodetic_to_ecef(const GeodeticPosition&
g)` (not `std::optional`) implements the standard prime-vertical-radius-of-
curvature formula (Technical Approach). Every finite `GeodeticPosition` —
including latitude/longitude values outside `[-π/2, π/2]`/`[-π, π]`, per
DD-1's no-validation policy — produces a well-defined finite ECEF point;
there is no input this formula cannot evaluate.

**Why:** The forward direction has no degenerate case: the formula is
closed-form trigonometry with no division that can reach zero for a finite
latitude, so wrapping it in `std::optional` per EDD-5 would be
signaling a failure mode that cannot occur — the same reasoning `DCM::
inverse()` (spec 2 DD-6) and `euler_to_dcm()` (spec 4 DD-2) already used for
their own always-succeeds operations.

**Alternatives rejected:** `std::optional<Vector<3>>` for API symmetry with
`ecef_to_geodetic()` — rejected; EDD-5 governs genuinely degenerate cases,
not applied uniformly for symmetry's own sake.

### DD-4: `NedEcefFrame` exposes four transform methods — a free-vector pair and an absolute-position pair — not one ambiguous pair

**Choice:** `NedEcefFrame` provides:
- `rotate_to_ecef(v_ned)` / `rotate_to_ned(v_ecef)` — pure rotation, no
  translation, for free vectors (velocity, acceleration, specific force,
  any relative displacement) that have no defined origin.
- `position_to_ecef(p_ned)` / `position_to_ned(p_ecef)` — rotation **and**
  translation via the reference point's ECEF origin, for absolute positions
  (e.g. "where is this ECEF-reported GPS fix relative to my launch site, in
  NED?").

**Why:** Per the user's explicit choice during spec planning, after
discussion of the risk in collapsing these into a single pair: NED and ECEF
have different origins (unlike Body↔NED, spec 5, where both frames share the
vehicle's origin and pure rotation is always correct). If `to_ecef()`/
`to_ned()` always added/subtracted the reference origin, passing a velocity
or acceleration vector through it would silently corrupt the result — a
footgun a nav/guidance consumer could easily hit without realizing a
"vector transform" call implicitly assumed the argument was a position.
Two clearly-named pairs make the free-vector-vs-position distinction
unmissable at the call site instead of relying on a doc comment.

**Alternatives rejected:** A single `to_ecef()`/`to_ned()` pair always
folding in the origin (position-only) — rejected by explicit user choice;
silently wrong for velocity/acceleration inputs. A single pair that is
rotation-only, with translation left entirely to the caller via `origin()`
— rejected; loses the practical convenience of direct position conversion,
which the user identified as the more common real-world use case.

### DD-5: `NedEcefFrame` wraps the NED→ECEF `DCM`, built directly from the closed-form North/East/Down-column matrix

**Choice:** `NedEcefFrame`'s internal `DCM` represents the passive transform
*from* local NED *to* ECEF (mirroring `BodyNedAttitude`'s local→outer-frame
convention, spec 5 DD-1) — i.e. `dcm().rotate(v_ned)` yields `v_ned`
expressed in ECEF coordinates. It is constructed directly from the standard
closed-form rotation matrix whose columns are the North, East, and Down unit
vectors expressed in ECEF at the reference latitude/longitude:

```
column North = (-sin(lat)cos(lon), -sin(lat)sin(lon),  cos(lat))
column East  = (-sin(lon),          cos(lon),           0)
column Down  = (-cos(lat)cos(lon), -cos(lat)sin(lon), -sin(lat))
```

built via `DCM::from_matrix(m).value()`.

**Why:** This matrix is orthonormal by construction — analytically, each
column is a unit vector (`sin²+cos²=1`) and the three columns are pairwise
orthogonal by direct dot-product expansion (a standard geodesy identity) —
so `is_orthonormal(1e-9)` (spec 2 DD-5) always passes and `.value()` can
never trigger `from_matrix()`'s `std::nullopt` path; this is the same
"provably safe by construction, not an unchecked assumption" reasoning
`euler_to_dcm()` (spec 4 DD-2) and `DCM::inverse()` (spec 2 DD-6) already
use for their own guaranteed-valid internal constructions. The NED→ECEF
(not ECEF→NED) storage direction keeps this type's convention consistent
with `BodyNedAttitude`'s local→outer-frame direction, and keeps this spec's
`DCM` chaining directly composable with spec 7's ECEF→ECI `DCM` per EDD-2
without an extra `inverse()` at the call site.

**Alternatives rejected:** Storing the ECEF→NED direction instead —
rejected for consistency with `BodyNedAttitude`'s local→outer convention
and to keep Body→NED→ECEF→ECI chain composition (EDD-2, epic Acceptance
Criteria) in the same left-to-right direction throughout. Building the
matrix by composing `DCM::from_axis_angle()` calls (mirroring `euler_to_dcm
()`'s approach, spec 4 DD-2) — considered, but the geodetic North/East/Down
construction does not decompose as cleanly onto two elementary axis
rotations as the 3-2-1 Euler sequence does, and the direct closed-form
matrix has an equally rigorous orthonormality proof, so the extra
indirection was not worth it.

### DD-6: `NedEcefFrame` has no default/identity constructor — an explicit reference point is required

**Choice:** `NedEcefFrame` has a single, `explicit`, non-default constructor
taking a `GeodeticPosition` reference point. Unlike `DCM`, `Quaternion`,
`EulerAngles`, and `BodyNedAttitude` (all of which have a meaningful
"aligned/no rotation" identity state), there is no reference point at which
NED and ECEF coincide or bear some canonical trivial relationship — every
reference point produces a genuinely different rotation and translation.
`reference()` and `origin()` accessors expose the constructed state for
inspection and for composition with spec 7.

**Why:** Following this epic's established "identity/default constructor"
pattern (`DCM::identity()`, `BodyNedAttitude::identity()`, etc.) here would
require inventing an arbitrary "default" reference point (e.g. the origin
of the geodetic coordinate system, lat=0/lon=0/alt=0) with no principled
claim to being more "default" than any other point on Earth — that would
misleadingly suggest a canonical/trivial case exists where none does.

**Alternatives rejected:** A default constructor defaulting to
`GeodeticPosition::zero()` (equator/prime meridian) — rejected; an arbitrary
point papering over the fact that this type has no true identity case, and
risks callers relying on an implicit default reference point by accident.

## Technical Approach

### Files

- `include/gnc/frames/geodetic.hpp` — new header, `gnc::frames` namespace.
- `src/geodetic.cpp` — new implementation file.
- `tests/test_geodetic.cpp` — new test executable.
- `include/gnc/frames/ned_ecef.hpp` — new header, `gnc::frames` namespace.
- `src/ned_ecef.cpp` — new implementation file.
- `tests/test_ned_ecef.cpp` — new test executable.

### Signatures

```cpp
// include/gnc/frames/geodetic.hpp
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
```

```cpp
// include/gnc/frames/ned_ecef.hpp
#pragma once

#include "gnc/frames/dcm.hpp"
#include "gnc/frames/geodetic.hpp"
#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Local NED (North-East-Down) tangent-plane frame anchored at a WGS84
// geodetic reference point, and its relationship to ECEF. Wraps the
// passive NED->ECEF DCM (DD-5) plus the reference point's ECEF origin.
// See DD-4 for the free-vector-rotation vs. absolute-position method
// split.
class NedEcefFrame
{
public:
    // No default constructor -- see DD-6.
    explicit NedEcefFrame(const GeodeticPosition& reference);

    // Free-vector rotation only (velocity, acceleration, any relative
    // displacement) -- no translation. See DD-4.
    gnc::math::Vector<3> rotate_to_ecef(
        const gnc::math::Vector<3>& v_ned) const;
    gnc::math::Vector<3> rotate_to_ned(
        const gnc::math::Vector<3>& v_ecef) const;

    // Absolute position conversion: rotation + translation via the
    // reference point's ECEF origin. See DD-4.
    gnc::math::Vector<3> position_to_ecef(
        const gnc::math::Vector<3>& p_ned) const;
    gnc::math::Vector<3> position_to_ned(
        const gnc::math::Vector<3>& p_ecef) const;

    // Underlying NED->ECEF DCM, for composing with spec 7's ECEF->ECI DCM
    // per EDD-2.
    DCM dcm() const;

    // Reference point's ECEF Cartesian origin: geodetic_to_ecef(reference()).
    gnc::math::Vector<3> origin() const;

    // Reference geodetic point as given to the constructor.
    GeodeticPosition reference() const;

private:
    GeodeticPosition reference_;
    gnc::math::Vector<3> origin_;
    DCM ned_to_ecef_;
};

}  // namespace gnc::frames
```

### Implementation notes (`src/geodetic.cpp`)

WGS84 constants (anonymous namespace, not exposed publicly):

```
kA   = 6378137.0                        // semi-major axis, meters
kF   = 1.0 / 298.257223563              // flattening
kB   = kA * (1.0 - kF)                  // semi-minor axis (~6356752.314245)
kE2  = kF * (2.0 - kF)                  // first eccentricity squared
kEp2 = (kA*kA - kB*kB) / (kB*kB)        // second eccentricity squared
```

```
GeodeticPosition()                       : lat_(0.0), lon_(0.0), alt_(0.0)
GeodeticPosition(lat, lon, alt)          : lat_(lat), lon_(lon), alt_(alt)

zero() -> GeodeticPosition()

latitude() const  -> lat_
longitude() const -> lon_
altitude() const  -> alt_

geodetic_to_ecef(g):                                              // DD-3
    sin_lat = sin(g.latitude()); cos_lat = cos(g.latitude());
    N = kA / sqrt(1.0 - kE2 * sin_lat * sin_lat);
    x = (N + g.altitude()) * cos_lat * cos(g.longitude());
    y = (N + g.altitude()) * cos_lat * sin(g.longitude());
    z = (N * (1.0 - kE2) + g.altitude()) * sin_lat;
    return Vector<3>(x, y, z);

ecef_to_geodetic(ecef):                                            // DD-2
    if (ecef.norm() < 1e-9) return std::nullopt;
    X = ecef(0); Y = ecef(1); Z = ecef(2);
    r2 = X*X + Y*Y;  r = sqrt(r2);
    F = 54.0 * kB*kB * Z*Z;
    G = r2 + (1.0 - kE2) * Z*Z - kE2 * (kA*kA - kB*kB);
    c = (kE2*kE2 * F * r2) / (G*G*G);
    s = std::cbrt(1.0 + c + sqrt(c*c + 2.0*c));
    P = F / (3.0 * (s + 1.0/s + 1.0) * (s + 1.0/s + 1.0) * G*G);
    Q = sqrt(1.0 + 2.0*kE2*kE2*P);
    r0 = -(P*kE2*r)/(1.0+Q)
         + sqrt(0.5*kA*kA*(1.0+1.0/Q) - P*(1.0-kE2)*Z*Z/(Q*(1.0+Q)) - 0.5*P*r2);
    U = sqrt((r - kE2*r0)*(r - kE2*r0) + Z*Z);
    V = sqrt((r - kE2*r0)*(r - kE2*r0) + (1.0-kE2)*Z*Z);
    z0 = kB*kB*Z / (kA*V);
    alt = U * (1.0 - kB*kB/(kA*V));
    lat = atan2(Z + kEp2*z0, r);
    lon = atan2(Y, X);
    return GeodeticPosition(lat, lon, alt);
```

### Implementation notes (`src/ned_ecef.cpp`)

```
NedEcefFrame(reference):                                          // DD-6
    reference_ = reference;
    origin_ = geodetic_to_ecef(reference);                        // DD-3, total
    lat = reference.latitude(); lon = reference.longitude();
    sin_lat = sin(lat); cos_lat = cos(lat);
    sin_lon = sin(lon); cos_lon = cos(lon);
    Matrix<3,3> m;
    // columns = North, East, Down expressed in ECEF -- see DD-5
    m.col(0) = Vector<3>(-sin_lat*cos_lon, -sin_lat*sin_lon,  cos_lat);
    m.col(1) = Vector<3>(-sin_lon,          cos_lon,           0.0);
    m.col(2) = Vector<3>(-cos_lat*cos_lon, -cos_lat*sin_lon, -sin_lat);
    ned_to_ecef_ = DCM::from_matrix(m).value();   // provably orthonormal, DD-5

rotate_to_ecef(v_ned) const:
    return ned_to_ecef_.rotate(v_ned);                             // DD-4

rotate_to_ned(v_ecef) const:
    return ned_to_ecef_.inverse().rotate(v_ecef);                  // DD-4

position_to_ecef(p_ned) const:
    return origin_ + ned_to_ecef_.rotate(p_ned);                   // DD-4

position_to_ned(p_ecef) const:
    return ned_to_ecef_.inverse().rotate(p_ecef - origin_);        // DD-4

dcm() const:
    return ned_to_ecef_;

origin() const:
    return origin_;

reference() const:
    return reference_;
```

### CMakeLists.txt edits

By the time this spec is implemented, spec 2 must already be landed
(`src/dcm.cpp`, `test_dcm`). Add `src/geodetic.cpp` and `src/ned_ecef.cpp`
to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/dcm.cpp
    src/geodetic.cpp
    src/ned_ecef.cpp
)
```

(Sources for any of specs 1, 3, 4, 5 that have also landed by then are
omitted above since this spec does not depend on them; the actual list at
implementation time includes whatever has already landed per the epic's
table order.)

Add two new test executables and CTest entries, mirroring the existing
`test_dcm` pattern:

```cmake
add_executable(
    test_geodetic
    tests/test_geodetic.cpp
)

target_link_libraries(
    test_geodetic
    PRIVATE
        gnc
)

add_test(
    NAME geodetic_test
    COMMAND test_geodetic
)

add_executable(
    test_ned_ecef
    tests/test_ned_ecef.cpp
)

target_link_libraries(
    test_ned_ecef
    PRIVATE
        gnc
)

add_test(
    NAME ned_ecef_test
    COMMAND test_ned_ecef
)
```

### Connection to existing code

`geodetic.hpp`/`geodetic.cpp` include only `gnc/math/linalg.hpp` (epic-04
spec 1) — no dependency on `DCM`, `Quaternion`, or any other spec-05 type.
`ned_ecef.hpp`/`ned_ecef.cpp` include `gnc/frames/dcm.hpp` (spec 2, for
`DCM`, `DCM::from_matrix()`, `DCM::rotate()`, `DCM::inverse()`) and
`gnc/frames/geodetic.hpp` (this spec, for `GeodeticPosition` and
`geodetic_to_ecef()`). Neither file includes `gnc/frames/quaternion.hpp`,
`quaternion_dcm.hpp`, `euler_angles.hpp`, or `body_ned.hpp` — per the
epic's table, this spec depends only on spec 2.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  ECEF↔ECI (spec 7), alternate ellipsoids/datums, and any geoid/MSL height
  model are not in scope for this spec.
- `double` scalar precision, angles in radians, throughout, per epic-04
  EDD-2 and epic-05 EDD-4's existing radians convention.
- Must use WGS84 ellipsoid parameters exclusively, per EDD-6 — no alternate
  datum support.
- Storage must use `gnc::math::Vector<3>`/`gnc::math::Matrix<3,3>` directly
  where applicable, per epic-05 EDD-1.
- `ecef_to_geodetic()` must never `assert()` or throw on a degenerate input
  — it returns `std::optional`, per EDD-5 and DD-2. `geodetic_to_ecef()`
  and every `NedEcefFrame` method must be total (DD-3, DD-4, DD-5) — none
  return `std::optional`.
- `NedEcefFrame`'s internal `DCM` must represent the passive NED→ECEF
  transform exactly as specified in DD-5, and `rotate_to_ecef()`/
  `position_to_ecef()` must implement EDD-3's passive convention.
- Must not modify `include/gnc/frames/dcm.hpp` or any other already-approved
  spec-05 header.

## Acceptance Criteria

- `GeodeticPosition()` and `GeodeticPosition::zero()` both have
  `latitude() == 0.0`, `longitude() == 0.0`, `altitude() == 0.0`.
- `GeodeticPosition(1.5, -2.5, 100.0)` has `latitude() == 1.5`,
  `longitude() == -2.5`, `altitude() == 100.0` exactly, including for
  out-of-conventional-range values (e.g. `latitude() == 4.0`, outside
  `[-π/2, π/2]`) — demonstrating DD-1's no-validation policy.
- `geodetic_to_ecef(GeodeticPosition(0.0, 0.0, 0.0))` returns a `Vector<3>`
  within 1e-6 m of `{6378137.0, 0.0, 0.0}` (WGS84 semi-major axis, the
  equator/prime-meridian point).
- `geodetic_to_ecef(GeodeticPosition(M_PI / 2.0, 0.0, 0.0))` returns a
  `Vector<3>` within 1e-6 m of `{0.0, 0.0, 6356752.314245}` (WGS84
  semi-minor axis, the north pole).
- `geodetic_to_ecef(GeodeticPosition(0.0, 0.0, 1000.0))` returns a
  `Vector<3>` within 1e-6 m of `{6379137.0, 0.0, 0.0}` (altitude adds
  directly along the local "up" direction at the equator).
- `ecef_to_geodetic({0.0, 0.0, 0.0})` returns `std::nullopt`.
- `ecef_to_geodetic({6378137.0, 0.0, 0.0})` returns a value within 1e-9 rad
  of `latitude() == 0.0`, `longitude() == 0.0` and within 1e-6 m of
  `altitude() == 0.0`.
- For `g = GeodeticPosition(radians(28.5), radians(-80.6), 100.0)` (an
  arbitrary non-trivial point), `ecef_to_geodetic(geodetic_to_ecef(g))`
  `has_value()` and round-trips to within 1e-9 rad (lat/lon) and 1e-6 m
  (altitude) of `g`.
- For `frame = NedEcefFrame(GeodeticPosition(0.0, 0.0, 0.0))` (equator/prime
  meridian reference), `frame.rotate_to_ecef({1.0, 0.0, 0.0})` (1 unit
  North) is within 1e-9 of `{0.0, 0.0, 1.0}`, `frame.rotate_to_ecef({0.0,
  1.0, 0.0})` (East) is within 1e-9 of `{0.0, 1.0, 0.0}`, and
  `frame.rotate_to_ecef({0.0, 0.0, 1.0})` (Down) is within 1e-9 of
  `{-1.0, 0.0, 0.0}`.
- For the same `frame`, `frame.origin()` is within 1e-6 m of
  `{6378137.0, 0.0, 0.0}` and equals `geodetic_to_ecef(frame.reference())`
  exactly.
- For the same `frame`, `frame.position_to_ecef({0.0, 0.0, 0.0})` equals
  `frame.origin()` within 1e-9, and `frame.position_to_ecef({1.0, 0.0,
  0.0})` is within 1e-9 of `{6378137.0, 0.0, 1.0}`.
- For `frame2 = NedEcefFrame(GeodeticPosition(radians(45.0), radians(-122.0),
  50.0))` and a test vector `v = {2.0, -1.0, 0.5}`,
  `frame2.rotate_to_ned(frame2.rotate_to_ecef(v))` equals `v` within 1e-9
  (free-vector round trip).
- For the same `frame2` and a test point `p = {10.0, -5.0, 2.0}`,
  `frame2.position_to_ned(frame2.position_to_ecef(p))` equals `p` within
  1e-9 (absolute-position round trip).
- For the same `frame2` and vector `v`, `frame2.position_to_ecef(v)` equals
  `frame2.origin() + frame2.rotate_to_ecef(v)` within 1e-9 — confirms DD-4's
  exact relationship between the free-vector and position-conversion method
  pairs, not an independently reimplemented formula.
- `NedEcefFrame(g).reference().latitude()`, `.longitude()`, `.altitude()`
  equal `g.latitude()`, `g.longitude()`, `g.altitude()` exactly, for
  `g = GeodeticPosition(0.3, -1.1, 25.0)`.

## Testing Requirements

`tests/test_geodetic.cpp` and `tests/test_ned_ecef.cpp`, both using plain
`assert()` and a `nearly_equal(double, double, double tol)` helper plus a
`vectors_nearly_equal` helper, mirroring `test_dcm.cpp`'s. Two named
tolerances are used throughout: `kAngleTol = 1e-9` (radians, unitless
direction components) and `kLengthTol = 1e-6` (meters).

`tests/test_geodetic.cpp`:

1. **Default/zero construction:** assert `GeodeticPosition()` and
   `GeodeticPosition::zero()` both yield `latitude() == 0.0`,
   `longitude() == 0.0`, `altitude() == 0.0`.
2. **Explicit construction, no validation:** `GeodeticPosition(1.5, -2.5,
   100.0)`; assert exact accessor values, including a case with
   `latitude() == 4.0` (outside `[-π/2, π/2]`) to demonstrate DD-1's
   no-validation policy.
3. **`geodetic_to_ecef()` at the equator/prime meridian:** assert result
   within `kLengthTol` of `{6378137.0, 0.0, 0.0}`.
4. **`geodetic_to_ecef()` at the north pole:** assert result within
   `kLengthTol` of `{0.0, 0.0, 6356752.314245}`.
5. **`geodetic_to_ecef()` altitude offset:** assert
   `geodetic_to_ecef(GeodeticPosition(0.0, 0.0, 1000.0))` is within
   `kLengthTol` of `{6379137.0, 0.0, 0.0}`.
6. **`ecef_to_geodetic()` origin failure:** assert `ecef_to_geodetic({0.0,
   0.0, 0.0})` is `!has_value()`.
7. **`ecef_to_geodetic()` inverts the equator worked example:** assert
   `ecef_to_geodetic({6378137.0, 0.0, 0.0})` `has_value()` with
   `latitude()`/`longitude()` within `kAngleTol` of `0.0` and `altitude()`
   within `kLengthTol` of `0.0`.
8. **Round trip, non-trivial point:** for `g = GeodeticPosition(radians
   (28.5), radians(-80.6), 100.0)`, assert
   `ecef_to_geodetic(geodetic_to_ecef(g))` `has_value()` and its
   `latitude()`/`longitude()`/`altitude()` are within `kAngleTol`/
   `kAngleTol`/`kLengthTol` of `g`'s.
9. **Round trip, second non-trivial point:** repeat test 8 for a distinct
   point (e.g. southern hemisphere, `GeodeticPosition(radians(-33.9),
   radians(151.2), 500.0)`), to exercise a different sign combination.

`tests/test_ned_ecef.cpp`:

1. **Worked North/East/Down example at the equator/prime meridian:** for
   `frame = NedEcefFrame(GeodeticPosition(0.0, 0.0, 0.0))`, assert
   `rotate_to_ecef({1,0,0})`, `rotate_to_ecef({0,1,0})`,
   `rotate_to_ecef({0,0,1})` are within `kAngleTol` of `{0,0,1}`,
   `{0,1,0}`, `{-1,0,0}` respectively.
2. **`origin()` matches `geodetic_to_ecef(reference())`:** for the same
   `frame`, assert `frame.origin()` equals `geodetic_to_ecef(frame.
   reference())` within `kLengthTol`, and is within `kLengthTol` of
   `{6378137.0, 0.0, 0.0}`.
3. **`position_to_ecef()` of the local origin:** assert
   `frame.position_to_ecef({0,0,0})` equals `frame.origin()` within
   `kLengthTol`.
4. **`position_to_ecef()` worked example:** assert
   `frame.position_to_ecef({1,0,0})` is within `kLengthTol` of
   `{6378137.0, 0.0, 1.0}`.
5. **Free-vector round trip at a non-trivial reference point:** for
   `frame2 = NedEcefFrame(GeodeticPosition(radians(45.0), radians(-122.0),
   50.0))` and `v = {2.0, -1.0, 0.5}`, assert
   `frame2.rotate_to_ned(frame2.rotate_to_ecef(v))` equals `v` within
   `kAngleTol`.
6. **Absolute-position round trip at the same reference point:** for the
   same `frame2` and `p = {10.0, -5.0, 2.0}`, assert
   `frame2.position_to_ned(frame2.position_to_ecef(p))` equals `p` within
   `kLengthTol`.
7. **`position_to_ecef()` equals `origin() + rotate_to_ecef()`:** for the
   same `frame2` and `v`, assert `frame2.position_to_ecef(v)` equals
   `frame2.origin() + frame2.rotate_to_ecef(v)` within `kLengthTol` —
   confirms DD-4's method pairs are exactly related, not independently
   reimplemented.
8. **`reference()` accessor round-trip:** for `g = GeodeticPosition(0.3,
   -1.1, 25.0)`, assert `NedEcefFrame(g).reference().latitude()`,
   `.longitude()`, `.altitude()` equal `g`'s exactly.
9. **`dcm()` is orthonormal:** for `frame2`, assert
   `frame2.dcm().is_orthonormal()` is `true` — confirms DD-5's
   provably-safe construction claim holds in practice, not just in theory.

## Out of Scope

- ECEF↔ECI transform (spec 7) — depends on this spec's output but is not
  implemented here.
- Full IAU-precision ECI, alternate geodetic datums/ellipsoids, and
  magnetic/gravity field models — epic-05's explicit out-of-scope list.
- Mean-sea-level (MSL) / orthometric height or any geoid model — DD-1;
  `GeodeticPosition::altitude()` is WGS84 ellipsoidal height only.
- Dedicated multi-hop convenience functions (e.g. a single `body_to_ecef()`
  composing spec 5 and this spec) — epic-05's scope boundary explicitly
  defers these; achievable by composing `BodyNedAttitude::dcm()` with
  `NedEcefFrame::dcm()` via `DCM::compose()`, per EDD-2.
- `operator+`, `operator-`, or any other operator overload on
  `NedEcefFrame`/`GeodeticPosition` — matches this epic's existing types'
  "named methods only" style.
- Any `assert()`- or exception-based error signaling in this spec —
  `ecef_to_geodetic()` uses `std::optional` exclusively (DD-2); every other
  operation in this spec is total (DD-3, DD-4, DD-5, DD-6).
- Validating or rejecting out-of-range latitude/longitude in
  `GeodeticPosition` — DD-1; the type stores whatever it is given.
