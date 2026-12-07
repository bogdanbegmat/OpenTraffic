#include "road_model.hpp"

#include <geom/matrix3.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

namespace ct_reference_road {
namespace {

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
Vec3 operator*(Vec3 a, float b) { return {a.x * b, a.y * b, a.z * b}; }
Vec3 operator/(Vec3 a, float b) { return a * (1.0f / b); }

float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 unit(Vec3 a)
{
    const double x = a.x, y = a.y, z = a.z;
    const double length = std::sqrt(x * x + y * y + z * z);
    if (length == 0)
        return {};
    const double inverse = 1.0 / length;
    return {float(x * inverse), float(y * inverse), float(z * inverse)};
}

Vec3 floatUnit(Vec3 a)
{
    const float length = float(std::sqrt(double(dot(a, a))));
    return length > 0 ? a / length : Vec3{};
}

Vec3 cross(Vec3 a, Vec3 b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Point3 maxPoint(Vec3 p) { return Point3(p.x, p.y, p.z); }
Vec3 roadPoint(Point3 p) { return {p.x, p.y, p.z}; }

Matrix3 spawnMatrix(const Pose& pose)
{
    return {maxPoint(pose.right), maxPoint(pose.forward), maxPoint(pose.up), maxPoint(pose.point)};
}

bool edgesCross(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
{
    const Vec3 first = b - a;
    const Vec3 second = d - c;
    const Vec3 firstNormal{-first.y, first.x, 0};
    const Vec3 secondNormal{-second.y, second.x, 0};
    return ((dot(c - a, firstNormal) > 0) != (dot(d - a, firstNormal) > 0)) &&
           ((dot(a - c, secondNormal) > 0) != (dot(b - c, secondNormal) > 0));
}

Vec3 stripOffset(Vec3 incoming, Vec3 outgoing, float width)
{
    const Vec3 first = floatUnit({-incoming.y, incoming.x, 0});
    const Vec3 second = floatUnit({-outgoing.y, outgoing.x, 0});
    const Vec3 bisector = floatUnit(first + second);
    const float projection = dot(bisector, second);
    return (projection > 0 ? bisector / projection : bisector) * width;
}

std::size_t usablePointCount(const Vec3* points, std::size_t count, bool closed)
{
    if (closed && count > 2 && points[0] == points[count - 1])
        return count - 1;
    return count;
}

Vec3 edgeIntersection(Vec3 start, Vec3 end, Vec3 edgeStart, Vec3 edgeEnd)
{
    const Vec3 edge = edgeEnd - edgeStart;
    const Vec3 normal{-edge.y, edge.x, 0.f};
    const float t = dot(edgeStart - start, normal) / dot(end - start, normal);
    return start * (1.f - t) + end * t;
}

std::array<Vec3, 33> crossingCurve(Vec3 a, Vec3 b, Vec3 from, Vec3 to)
{
    const float handle = maxPoint(b - a).Length() * .4f;
    const Vec3 controlA = a + from * handle, controlB = b - to * handle;
    std::array<Vec3, 33> curve;
    for (unsigned i = 0; i < curve.size(); ++i) {
        const float t = static_cast<float>(i) / 32.f, u = 1.f - t;
        curve[i] = (a * u + (controlA * t) * 3.f) * (u * u) +
                   ((controlB * u) * 3.f + b * t) * (t * t);
    }
    return curve;
}

} // namespace

Vec3 LaneOffset(Vec3 incoming, Vec3 outgoing, float width)
{
    return stripOffset(incoming, outgoing, width);
}

struct Network::SpawnBlocker {
    Matrix3 inverse;
    float halfWidth, halfLength;

    SpawnBlocker(const Pose& pose, float width, float length)
        : inverse(spawnMatrix(pose)), halfWidth(width), halfLength(length)
    {
        inverse.SetRow(2, Point3(0.f, 0.f, 1.f));
        inverse.Invert();
    }

    bool contains(const Point3& point, float height) const
    {
        const Point3 p = point * inverse;
        return std::abs(p.x) <= halfWidth && std::abs(p.y) <= halfLength && std::abs(p.z) <= height;
    }
};

bool Network::Bounds::strictlyContains(Vec3 point) const
{
    return minX < point.x && point.x < maxX && minY < point.y && point.y < maxY;
}

void Network::Bounds::unite(Bounds other)
{
    minX = std::min(minX, other.minX);
    minY = std::min(minY, other.minY);
    maxX = std::max(maxX, other.maxX);
    maxY = std::max(maxY, other.maxY);
}

Vec3 Network::Strip::local(Vec3 world) const
{
    // The inverse uses a vertical third axis, even on a sloped strip.
    return inverseX * world.x + inverseY * world.y + inverseZ * world.z + inverseTranslation;
}

Network::Network(const Road* roads, std::size_t count, float alignmentDistance,
                 std::span<const Crossing> crossings, std::span<const SpecialStrip> specials,
                 float sceneKmhPerUnitPerSecond)
    : alignmentDistance_(alignmentDistance), sceneKmhPerUnitPerSecond_(sceneKmhPerUnitPerSecond)
{
    for (std::size_t i = 0; i <= count; ++i) {
        for (const auto& special : specials) {
            if (std::min(special.roadIndex, count) == i)
                addStrip(special.corners, speedLimit(special.speed, special.speedKmh, special.speedMultiplier),
                         special.classes, special.bus, special.parking);
        }
        if (i < count)
            add(roads[i]);
    }
    for (const auto& crossing : crossings)
        add(crossing, {roads, count});
    if (strips_.empty())
        return;
    const Vec3 first = strips_.front().corners.front();
    Bounds bounds{first.x, first.y, first.x, first.y};
    for (const Strip& strip : strips_) {
        for (const Vec3 p : strip.corners)
            bounds.unite({p.x, p.y, p.x, p.y});
    }
    const float centerX = (bounds.minX + bounds.maxX) * .5f;
    const float centerY = (bounds.minY + bounds.maxY) * .5f;
    const float radius = std::max(bounds.maxX - bounds.minX, bounds.maxY - bounds.minY) * .5f;
    std::vector<std::size_t> candidates(strips_.size());
    std::iota(candidates.begin(), candidates.end(), std::size_t{0});
    build({centerX - radius, centerY - radius, centerX + radius, centerY + radius},
          std::move(candidates), 0);
}

float Network::speedLimit(float metresPerSecond, float kilometresPerHour, float multiplier) const
{
    if (!(sceneKmhPerUnitPerSecond_ > 0.f))
        return metresPerSecond;
    if (!(kilometresPerHour >= 0.f))
        return (metresPerSecond * 3.6f) / sceneKmhPerUnitPerSecond_;
    return (kilometresPerHour / sceneKmhPerUnitPerSecond_) * multiplier;
}

void Network::add(const Road& road)
{
    if (!road.points || road.count < 2 || !(road.width > 0))
        return;

    const std::size_t pointCount = usablePointCount(road.points, road.count, road.closed);
    const std::size_t segmentCount = road.closed ? pointCount : pointCount - 1;
    const float shiftInStrips = road.shift / road.width;
    const float limit = speedLimit(road.speed, road.speedKmh);
    std::vector<Vec3> offsets(pointCount);
    for (std::size_t i = 0; i < pointCount; ++i) {
        const Vec3& point = road.points[i];
        const Vec3 previous = i ? road.points[i - 1] : road.points[pointCount - 1];
        const Vec3 next = road.points[(i + 1) % pointCount];
        const Vec3 incoming = !road.closed && i == 0 ? next - point : point - previous;
        const Vec3 outgoing = !road.closed && i == pointCount - 1 ? incoming : next - point;
        offsets[i] = stripOffset(incoming, outgoing, road.width);
    }

    // Negative signed strip indices lie to the right of the spline.
    for (int lane = -static_cast<int>(road.forwardLanes);
         lane < static_cast<int>(road.backwardLanes); ++lane) {
        const float side = static_cast<float>(lane) + shiftInStrips;
        const bool alongSpline = (lane < 0) != road.reverse;
        for (std::size_t i = 0; i < segmentCount; ++i) {
            const std::size_t next = (i + 1) % pointCount;
            const std::size_t a = alongSpline ? i : next;
            const std::size_t b = alongSpline ? next : i;
            const float left = alongSpline ? side + 1 : side;
            const float right = alongSpline ? side : side + 1;
            const std::array<Vec3, 4> corners{
                road.points[a] + offsets[a] * right,
                road.points[b] + offsets[b] * right,
                road.points[b] + offsets[b] * left,
                road.points[a] + offsets[a] * left
            };
            addStrip(corners, limit, road.classes);
        }
    }
}

void Network::addStrip(const std::array<Vec3, 4>& corners, float speed, unsigned classes,
                       bool bus, bool parking)
{
    // The original uses one random draw per authored lane segment during placement,
    // including zero-area segments that cannot support a vehicle.
    spawnStrips_.push_back(std::numeric_limits<std::size_t>::max());
    const auto& [p0, p1, p2, p3] = corners;
    Strip strip{};
    strip.origin = (p0 + p1 + p2 + p3) * .25f;
    strip.forward = unit(-p0 + p1 + p2 - p3);
    const Vec3 across = -p0 - p1 + p2 + p3;
    strip.lateral = unit(across - strip.forward * dot(strip.forward, across));
    const float determinant = strip.forward.x * strip.lateral.y - strip.forward.y * strip.lateral.x;
    if (std::abs(determinant) <= std::numeric_limits<float>::epsilon())
        return;
    const float inverseDet = 1.0f / determinant;
    const Vec3 f = strip.forward, l = strip.lateral;
    strip.inverseX = Vec3{l.y, -f.y, f.y * l.z - f.z * l.y} * inverseDet;
    strip.inverseY = Vec3{-l.x, f.x, f.z * l.x - f.x * l.z} * inverseDet;
    strip.inverseZ = {0, 0, determinant * inverseDet};
    strip.inverseTranslation = -(strip.inverseX * strip.origin.x +
        strip.inverseY * strip.origin.y + strip.inverseZ * strip.origin.z);
    for (const Vec3 corner : corners) {
        const Vec3 local = strip.local(corner);
        strip.halfLength = std::max(strip.halfLength, std::abs(local.x));
        strip.halfWidth = std::max(strip.halfWidth, std::abs(local.y));
    }
    if (!(strip.halfLength > 0 && strip.halfWidth > 0))
        return;
    strip.speed = speed;
    strip.classes = classes;
    strip.bus = bus;
    strip.parking = parking;
    strip.corners = corners;
    spawnStrips_.back() = strips_.size();
    strips_.push_back(strip);
    allowedClasses_ |= classes;
}

void VisitCrossing(const Crossing& crossing, std::span<const Road> roads, CrossingVisitor& visitor)
{
    if (!crossing.points || crossing.count < 2)
        return;
    const auto pointCount = usablePointCount(crossing.points, crossing.count, crossing.closed);
    const auto edgeCount = crossing.closed ? pointCount : pointCount - 1;
    std::vector<CrossingPortal> portals;
    for (std::size_t i = 0; i < edgeCount; ++i) {
        const Vec3 edgeStart = crossing.points[i], edgeEnd = crossing.points[(i + 1) % pointCount];
        for (const auto& road : roads) {
            if (!road.points || road.count < 2 || !(road.width > 0.f))
                continue;
            const auto roadPoints = usablePointCount(road.points, road.count, road.closed);
            const auto chords = road.closed ? roadPoints : roadPoints - 1;
            for (std::size_t k = 0; k < chords; ++k) {
                const Vec3 a = road.points[k], b = road.points[(k + 1) % roadPoints];
                if (!edgesCross(a, b, edgeStart, edgeEnd))
                    continue;
                const Vec3 forward = roadPoint(maxPoint(b - a).Normalize());
                const Vec3 offset = roadPoint(Point3(-forward.y, forward.x, 0.f).Normalize()) * road.width;
                const Vec3 center = edgeIntersection(a, b, edgeStart, edgeEnd) + offset * (road.shift / road.width);
                if (road.forwardLanes) {
                    const Vec3 p = road.reverse ? center : center + offset * -static_cast<float>(road.forwardLanes);
                    portals.push_back({p, road.reverse ? -forward : forward,
                        road.reverse ? -offset : offset, road.forwardLanes, road.classes});
                }
                if (road.backwardLanes) {
                    const Vec3 p = road.reverse ? center : center + offset * static_cast<float>(road.backwardLanes);
                    portals.push_back({p, road.reverse ? forward : -forward,
                        road.reverse ? offset : -offset, road.backwardLanes, road.classes});
                }
            }
        }
    }
    for (const auto& portal : portals) visitor.portal(portal);
    if (!(crossing.left || crossing.right)) return;
    for (const auto& from : portals) {
        for (const auto& to : portals) {
            const Vec3 delta = to.point - from.point;
            if (!(dot(delta, from.forward) > 0.f && dot(delta, to.forward) > 0.f))
                continue;
            const float turn = dot(delta, from.lateral);
            if (!((turn > 0.f && crossing.left) || (turn < 0.f && crossing.right)))
                continue;
            const auto right = crossingCurve(from.point, to.point, from.forward, to.forward);
            const auto left = crossingCurve(from.point + from.lateral * float(from.lanes),
                to.point + to.lateral * float(to.lanes), from.forward, to.forward);
            visitor.turn(right, left, from.classes & to.classes);
        }
    }
}

void Network::add(const Crossing& crossing, std::span<const Road> roads)
{
    if (!(crossing.left || crossing.right)) return;
    struct Builder final : CrossingVisitor {
        Network& network;
        float speed;
        Builder(Network& network, float speed) : network(network), speed(speed) {}
        void turn(const TurnEdge& right, const TurnEdge& left, unsigned classes) override {
            for (std::size_t s = 0; s + 1 < right.size(); ++s)
                network.addStrip({right[s], right[s + 1], left[s + 1], left[s]}, speed, classes);
        }
    } builder(*this, speedLimit(crossing.speed, crossing.speedKmh));
    VisitCrossing(crossing, roads, builder);
}

bool Network::Strip::intersects(Bounds box) const
{
    // At a shared endpoint the signed-side test depends on edge direction.
    // Both horizontal edges face +X and both vertical edges face +Y.
    constexpr unsigned boxEdges[][2]{{0, 1}, {2, 3}, {0, 2}, {1, 3}};
    const Vec3 boxCorners[]{
        {box.minX, box.minY, 0}, {box.maxX, box.minY, 0},
        {box.minX, box.maxY, 0}, {box.maxX, box.maxY, 0}
    };
    for (std::size_t i = 0; i < 4; ++i) {
        if (box.strictlyContains(corners[i]))
            return true;
        const Vec3 point = local(boxCorners[i]);
        if (std::abs(point.x) < halfLength && std::abs(point.y) < halfWidth)
            return true;
        const auto next = (i + 1) % 4;
        for (const auto& edge : boxEdges) {
            if (edgesCross(corners[i], corners[next], boxCorners[edge[0]], boxCorners[edge[1]]))
                return true;
        }
    }
    return false;
}

std::size_t Network::build(Bounds bounds, std::vector<std::size_t> candidates, unsigned depth)
{
    const float centerX = (bounds.minX + bounds.maxX) * .5f;
    const float centerY = (bounds.minY + bounds.maxY) * .5f;
    const std::size_t node = nodes_.size();
    nodes_.push_back({centerX, centerY, {}, {}});
    if (depth >= 16 || candidates.size() <= 5 * depth) {
        nodes_[node].strips = std::move(candidates);
        return node;
    }
    const float stepX = (bounds.maxX - bounds.minX) * .5f;
    const float stepY = (bounds.maxY - bounds.minY) * .5f;
    const float sizeThreshold = 4 * stepX;
    for (const auto i : candidates) {
        const Strip& strip = strips_[i];
        if (std::min(strip.halfLength, strip.halfWidth) >= sizeThreshold)
            nodes_[node].strips.push_back(i);
    }
    for (unsigned index = 0; index < 4; ++index) {
        const auto x = index & 1;
        const auto y = index >> 1;
        const Bounds area{
            bounds.minX + stepX * x, bounds.minY + stepY * y,
            bounds.minX + stepX * (x + 1), bounds.minY + stepY * (y + 1)
        };
        std::vector<std::size_t> members;
        for (const auto i : candidates) {
            const Strip& strip = strips_[i];
            if (std::min(strip.halfLength, strip.halfWidth) < sizeThreshold && strip.intersects(area))
                members.push_back(i);
        }
        const auto child = build(area, std::move(members), depth + 1);
        nodes_[node].children[index] = child;
    }
    return node;
}
void Network::visit(std::size_t index, const Probe& probe, Sample& result) const
{
    const Node& node = nodes_[index];
    if (node.children.front()) {
        const unsigned quadrant = (probe.point.x > node.centerX ? 1u : 0u) +
                                  (probe.point.y > node.centerY ? 2u : 0u);
        visit(node.children[quadrant], probe, result);
    }
    for (const auto i : node.strips) {
        const Strip& strip = strips_[i];
        const Vec3 local = strip.local(probe.point);
        if (std::abs(local.x) > strip.halfLength || std::abs(local.y) > strip.halfWidth ||
            std::abs(local.z) > probe.verticalTolerance)
            continue;
        if (probe.interior) {
            result.progress = 16.0 - probe.depth;
            if (strip.bus || strip.parking)
                result.stationWeight = -20.0;
        }
        const float alignment = dot(probe.forecastForward, strip.forward);
        if (probe.classIndex >= 3 || !(strip.classes & (1u << probe.classIndex)) || alignment < 0)
            continue;
        float score = 1.0f;
        if (probe.interior) {
            const float lateral = 1 - std::abs(local.y / strip.halfWidth);
            const float relative = std::abs(dot(probe.vehicleRight, strip.lateral));
            score = (score + 3 * lateral) * std::asin(alignment);
            score *= 4 - 3 * std::abs(relative - probe.alignmentBias);
        }
        result.onRoad = true;
        result.score = std::max(result.score, static_cast<double>(score));
        if (probe.interior && ((strip.bus && probe.wantsBusStop) || (strip.parking && probe.wantsParking))) {
            result.stationWeight = 16.0 - probe.depth;
            result.speed = std::min(result.speed, strip.speed);
        }
        const float unitScale = sceneKmhPerUnitPerSecond_ > 0.f ? sceneKmhPerUnitPerSecond_ : 3.6f;
        result.speed = std::min(result.speed, strip.speed + 10.0f * probe.depth / unitScale);
    }
}

Sample Network::query(const Probe& probe) const
{
    Sample result;
    if (!nodes_.empty())
        visit(0, probe, result);
    return result;
}

void Network::alignAt(std::size_t index, Pose& pose, float& tolerance) const
{
    const Node& node = nodes_[index];
    if (node.children.front()) {
        const unsigned quadrant = (pose.point.x > node.centerX ? 1u : 0u) +
                                  (pose.point.y > node.centerY ? 2u : 0u);
        alignAt(node.children[quadrant], pose, tolerance);
    }
    for (const auto i : node.strips) {
        const Strip& strip = strips_[i];
        const Vec3 local = strip.local(pose.point);
        const float height = std::abs(local.z);
        if (std::abs(local.x) > strip.halfLength || std::abs(local.y) > strip.halfWidth ||
            height > tolerance)
            continue;
        tolerance = height;
        if (height < alignmentDistance_)
            continue;
        pose.point = strip.forward * local.x + strip.lateral * local.y + strip.origin;
        pose.up = cross(strip.forward, strip.lateral);
        pose.forward = unit(pose.forward - pose.up * dot(pose.forward, pose.up));
        pose.right = cross(pose.forward, pose.up);
    }
}

Pose Network::align(Pose pose, float verticalTolerance) const
{
    if (!nodes_.empty())
        alignAt(0, pose, verticalTolerance);
    return pose;
}
Placement Network::placeSingle(RandGenerator& random, float halfWidth, float halfLength,
                               float extraLength, float verticalTolerance,
                               unsigned classIndex) const
{
    random.Rand01(); // A one-element actor shuffle still draws a random number.
    return placeActor(random, {halfWidth, halfLength, extraLength, verticalTolerance, classIndex}, 0.f, {});
}

FleetPlacement Network::placeFleet(RandGenerator& random, std::span<const SpawnVehicle> vehicles,
                                    std::span<const SpawnObstacle> obstacles, std::span<const float> phases) const
{
    FleetPlacement fleet{std::vector<Placement>(vehicles.size()), std::vector<std::size_t>(vehicles.size())};
    std::iota(fleet.order.begin(), fleet.order.end(), std::size_t{0});
    for (std::size_t i = 0; i < fleet.placements.size(); ++i)
        fleet.placements[i].phase = phases.empty() ? random.Rand01() * 3.14159274f * 2.f : phases[i];
    const float count = static_cast<float>(vehicles.size());
    for (std::size_t& index : fleet.order) {
        const auto other = static_cast<std::size_t>(random.Rand01() * count);
        std::swap(index, fleet.order[std::min(other, fleet.order.size() - 1)]);
    }

    std::vector<SpawnBlocker> blockers;
    blockers.reserve(obstacles.size() + vehicles.size());
    for (const auto& obstacle : obstacles)
        blockers.emplace_back(obstacle.pose, obstacle.halfWidth, obstacle.halfLength);
    for (const std::size_t index : fleet.order) {
        const auto& vehicle = vehicles[index];
        auto& placement = fleet.placements[index];
        placement = placeActor(random, vehicle, placement.phase, blockers);
        if (placement.accepted)
            blockers.emplace_back(placement.pose, vehicle.halfWidth * 2.f, vehicle.halfLength);
    }
    return fleet;
}

Placement Network::placeActor(RandGenerator& random, const SpawnVehicle& vehicle, float phase,
                              std::span<const SpawnBlocker> blockers) const
{
    Placement result{};
    result.phase = phase;
    result.driverId = random.rand();
    result.speedFactor = std::exp(.2f * random.Rand11());
    if (strips_.empty())
        return result;

    Matrix3 quarterTurn;
    quarterTurn.RotateZ(-1.57079637f);
    for (unsigned attempt = 0; attempt < 1000; ++attempt) {
        result.attempts = attempt + 1;
        float best = -1;
        std::size_t selected = 0;
        for (const auto i : spawnStrips_) {
            const float draw = random.Rand01();
            if (i == std::numeric_limits<std::size_t>::max()) continue;
            const float weight = strips_[i].halfLength / draw;
            if (weight > best) {
                best = weight;
                selected = i;
            }
        }
        const Strip& strip = strips_[selected];
        const float along = strip.halfLength * random.Rand11();
        const Matrix3 stripFrame(maxPoint(strip.forward), maxPoint(strip.lateral),
                                 maxPoint(cross(strip.forward, strip.lateral)), maxPoint(strip.origin));
        Matrix3 frame = quarterTurn * stripFrame;
        frame.SetTrans(stripFrame * Point3(along, 0.0f, 0.0f));
        const Vec3 right = roadPoint(frame.GetRow(0));
        const Vec3 forward = roadPoint(frame.GetRow(1));
        bool clear = true;
        for (int probe = 0; probe < 100; ++probe) {
            const float y = (vehicle.halfLength + vehicle.extraLength) * random.Rand11();
            const float x = vehicle.halfWidth * random.Rand11();
            // A rejected candidate still consumes all footprint draws.
            if (!clear)
                continue;
            const Point3 point = frame * Point3(x, y, 0.0f);
            const auto sample = query({roadPoint(point), right, forward, vehicle.verticalTolerance, 0,
                                       vehicle.classIndex, false});
            clear = sample.onRoad && std::none_of(blockers.begin(), blockers.end(), [&](const SpawnBlocker& block) {
                return block.contains(point, vehicle.verticalTolerance);
            });
        }
        if (clear) {
            result.accepted = true;
            result.strip = selected;
            result.pose = {roadPoint(frame.GetTrans()), forward, right, roadPoint(frame.GetRow(2))};
            result.phase = random.Rand01() * 3.14159274f * 2.0f;
            break;
        }
    }
    return result;
}

} // namespace ct_reference_road
