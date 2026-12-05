#pragma once

#include "road_model.hpp"
#include "drive_signal.hpp"
#include "fleet_interactions.hpp"
#include "suspension.hpp"
#include "vendor_motion.h"

#include <array>
#include <functional>
#include <span>

namespace ct {

struct DriveRoad {
    std::vector<ct_reference_road::Vec3> points;
    CtRoad settings;
};

struct DriveRig {
    CtVehicle settings;
    CtSuspensionGeometry suspension;
    bool nativeOffsets=false;
};

// Only the live vehicle object owns this state. A trace uses a copy until it
// has committed its animation.
struct DriveActorState {
    Matrix3 base;
    CtSuspensionState suspension;
    float speed{}, acceleration{}, steering{}, frontRoll{}, rearRoll{};
    std::array<float,4> history{};
    double phase{};
    float factor{1.f};
    bool hasPlan=false;
    bool hasTakenStep=false;
};

float DrawActorPhase(RandGenerator& random);

using ReadDriveSignals = std::function<void(TimeValue,float,DriveSignalLayers&)>;
using ReadFleetControls = std::function<void(TimeValue,std::vector<FleetControl>&)>;

// Trace one vehicle on a road surface with the established single-rig solver.
std::shared_ptr<const RigCurves> DriveOnRoad(const std::vector<DriveRoad>& roads, const DriveRig& rig,
    TimeValue first, TimeValue last, int ticksPerFrame, double unitsPerMetre,
    RandGenerator& random, DriveActorState& actor, const CtWheelContact& surface,
    const std::function<bool(double)>& progress, const ReadDriveSignals& readSignals = {});

// The returned curves correspond to the incoming rigs in scene order.
// The surface callback reads immutable, pre-captured geometry from the physics workers.
std::vector<std::shared_ptr<const RigCurves>> DriveFleet(const std::vector<DriveRoad>& roads,
    std::span<const DriveRig> rigs, TimeValue first, TimeValue last, int ticksPerFrame,
    double unitsPerMetre, RandGenerator& random, std::span<DriveActorState> actors,
    const CtWheelContact& surface,
    const std::function<bool(double)>& progress, const ReadDriveSignals& readSignals = {},
    std::span<const ct_reference_road::Crossing> crossings = {},
    std::span<const ct_reference_road::SpawnObstacle> obstacles = {},
    const ReadFleetControls& readControls = {},
    std::span<const ct_reference_road::SpecialStrip> specialStrips = {});

} // namespace ct
