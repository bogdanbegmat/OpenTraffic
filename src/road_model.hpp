#pragma once

#include <randgenerator.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace ct_reference_road {

// All spatial inputs use one coordinate unit. Road speeds are metres per second.
struct Vec3 {
    float x{}, y{}, z{};
    bool operator==(const Vec3&) const = default;
};

struct Road {
    const Vec3* points{};
    std::size_t count{};
    unsigned forwardLanes{};
    unsigned backwardLanes{};
    unsigned classes{7};
    bool closed{};
    bool reverse{};
    float width{};
    float shift{};
    float speed{};
    float speedKmh{-1.f};
};

struct Crossing {
    const Vec3* points{};
    std::size_t count{};
    bool closed{}, left{}, right{};
    float speed{};
    float speedKmh{-1.f};
};

Vec3 LaneOffset(Vec3 incoming, Vec3 outgoing, float width);

struct CrossingPortal {
    Vec3 point, forward, lateral;
    unsigned lanes, classes;
};
using TurnEdge = std::array<Vec3, 33>;

class CrossingVisitor {
public:
    virtual void portal(const CrossingPortal&) {}
    virtual void turn(const TurnEdge& right, const TurnEdge& left, unsigned classes) = 0;
};
void VisitCrossing(const Crossing& crossing, std::span<const Road> roads, CrossingVisitor& visitor);

struct SpecialStrip {
    std::array<Vec3, 4> corners;
    unsigned classes;
    float speed;
    bool bus{}, parking{};
    std::size_t roadIndex{};
    float speedKmh{-1.f}, speedMultiplier{1.f};
};

struct Probe {
    Vec3 point;
    Vec3 vehicleRight;
    Vec3 forecastForward;
    float verticalTolerance{};
    int depth{};
    unsigned classIndex{};
    bool interior{};
    float alignmentBias{1.0f};
    bool wantsBusStop{}, wantsParking{};
};

struct Sample {
    double score{-100.0};
    float speed{std::numeric_limits<float>::infinity()};
    bool onRoad{};
    // Interior probes inside any strip record a route lookahead weight.
    double progress{};
    double stationWeight{};
};

struct Pose {
    Vec3 point;
    Vec3 forward;
    Vec3 right;
    Vec3 up;
    bool operator==(const Pose&) const = default;
};

struct Placement {
    std::uint32_t driverId{};
    float speedFactor{1.0f};
    float phase{};
    unsigned attempts{};
    std::size_t strip{};
    Pose pose{};
    bool accepted{};
};

struct SpawnVehicle {
    float halfWidth, halfLength, extraLength, verticalTolerance;
    unsigned classIndex;
};

struct SpawnObstacle {
    Pose pose;
    float halfWidth, halfLength;
};

struct FleetPlacement {
    std::vector<Placement> placements;
    std::vector<std::size_t> order;
};

class Network {
public:
    // The points are consumed during construction and do not have to outlive the network.
    Network(const Road* roads, std::size_t count, float alignmentDistance = .1f,
            std::span<const Crossing> crossings = {}, std::span<const SpecialStrip> specials = {},
            float sceneKmhPerUnitPerSecond = 0.f);
    Sample query(const Probe& probe) const;
    Pose align(Pose pose, float verticalTolerance) const;
    float sceneSpeed(float limit, float metresPerUnit) const {
        return sceneKmhPerUnitPerSecond_ > 0.f ? limit : limit / metresPerUnit;
    }
    Placement placeSingle(RandGenerator& random, float halfWidth, float halfLength,
                          float extraLength, float verticalTolerance, unsigned classIndex) const;
    FleetPlacement placeFleet(RandGenerator& random, std::span<const SpawnVehicle> vehicles,
                             std::span<const SpawnObstacle> obstacles = {},
                             std::span<const float> phases = {}) const;

    std::size_t size() const { return strips_.size(); }
    bool allowsClass(unsigned classIndex) const {
        return classIndex < 3 && (allowedClasses_ & (1u << classIndex));
    }

private:
    struct SpawnBlocker;
    struct Bounds {
        float minX, minY, maxX, maxY;
        bool strictlyContains(Vec3 point) const;
        void unite(Bounds other);
    };

    struct Strip {
        Vec3 origin, forward, lateral;
        Vec3 inverseX, inverseY, inverseZ, inverseTranslation;
        float halfLength{}, halfWidth{};
        float speed;
        unsigned classes;
        bool bus{}, parking{};
        std::array<Vec3, 4> corners;

        Vec3 local(Vec3 world) const;
        bool intersects(Bounds box) const;
    };

    struct Node {
        float centerX{}, centerY{};
        std::array<std::size_t, 4> children{};
        std::vector<std::size_t> strips;
    };

    std::vector<Strip> strips_;
    unsigned allowedClasses_{};
    std::vector<std::size_t> spawnStrips_;
    std::vector<Node> nodes_;
    float alignmentDistance_;
    float sceneKmhPerUnitPerSecond_;

    void add(const Road& road);
    void add(const Crossing& crossing, std::span<const Road> roads);
    void addStrip(const std::array<Vec3, 4>& corners, float speed, unsigned classes,
                  bool bus = false, bool parking = false);
    float speedLimit(float metresPerSecond, float kilometresPerHour, float multiplier = 1.f) const;
    Placement placeActor(RandGenerator& random, const SpawnVehicle& vehicle, float phase,
                         std::span<const SpawnBlocker> blockers) const;
    std::size_t build(Bounds bounds, std::vector<std::size_t> candidates, unsigned depth);
    void visit(std::size_t node, const Probe& probe, Sample& result) const;
    void alignAt(std::size_t node, Pose& pose, float& tolerance) const;
};

} // namespace ct_reference_road
