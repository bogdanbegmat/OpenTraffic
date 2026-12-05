
#pragma once

#include <array>
#include <functional>
#include "driving.hpp"

// World and wheel dimensions are metres. Frames use +X right, +Y forward and +Z up.
struct CtSuspensionFrame {
    CtPoint position{};
    CtPoint right{1., 0., 0.};
    CtPoint forward{0., 1., 0.};
    CtPoint up{0., 0., 1.};
};

struct CtSuspensionWheel {
    CtPoint center{};
    double halfWidth = 0.;
    double radius = 0.; // Fore/aft half-size, Wheel_Size.y.
};

struct CtSuspensionGeometry {
    double halfWidth = 0.;
    double halfLength = 0.;
    double height = 0.;
    double rigidity = 0.;
    std::array<CtSuspensionWheel, 6> wheels{};
    std::size_t wheelCount = 0;
};

// Return the nearest intersection fraction along start + segment * fraction.
// Both vectors are in metres. A return value of 1 or NaN means no nearer hit.
using CtWheelContact = std::function<float(CtPoint start, CtPoint segment)>;

struct CtSuspensionState {
    CtSuspensionFrame chassis{};
    std::array<double, 6> extension{};
    std::size_t contacts{};
    double pitchRate = 0.;
    double rollRate = 0.;
    double heaveSpeed = 0.;
};

// Sample the tyre footprints at the current chassis frame.
void ct_sample_wheel_contact(CtSuspensionState& state, const CtSuspensionGeometry& geometry,
                             double unitsPerMetre, const CtWheelContact& contact);

// Advance one physics step from the previous wheel extensions. Turn is the
// signed base heading change during this step, in radians.
void ct_advance_suspension(CtSuspensionState& state, const CtSuspensionGeometry& geometry,
                           const CtSuspensionFrame& base, double previousSpeed,
                           double speed, double turn, double dt, double unitsPerMetre,
                           const CtWheelContact& contact);
