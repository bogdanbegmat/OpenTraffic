#pragma once

#include "road_model.hpp"

#include <geom/matrix3.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace ct {

enum class FleetServiceKind { BusStop, Parking };

struct FleetServiceArea {
    FleetServiceKind kind;
    Matrix3 transform;
    float width, length;
    bool reverse;
    float accessAngleDegrees;
    std::size_t roadIndex;
};

template<class Visitor>
inline void VisitParkingApproach(float width,float length,float angleDegrees,Visitor&& visit) {
    if (!std::isfinite(angleDegrees) || angleDegrees == 0.f) return;
    const float halfLength = length * .5f;
    const float halfWidth = width * .5f;
    const float angle = std::clamp(angleDegrees, -90.f, 90.f) * .0174532924f;
    const int segments = std::max(1, int(6.f * std::abs(angle)));
    const float signedWidth = angle < 0.f ? -halfWidth : halfWidth;
    const float centerX = 3.f * signedWidth;
    const float rightRadius = angle < 0.f ? 4.f : 2.f;
    const float leftRadius = angle < 0.f ? 2.f : 4.f;
    const auto arcPoint = [&](int i, float radius) {
        const float theta = (float(i) * angle) / float(segments);
        const float x = -std::cos(theta) * signedWidth;
        const float y = -std::sin(theta) * signedWidth;
        return Point3(centerX + x * radius, -halfLength + y * radius, 0.f);
    };
    for (int i = 0; i < segments; ++i) {
        visit(arcPoint(i,rightRadius),arcPoint(i+1,rightRadius),arcPoint(i,leftRadius),arcPoint(i+1,leftRadius));
    }
}

inline void AppendFleetServiceStrips(std::vector<ct_reference_road::SpecialStrip>& output,
                                     const FleetServiceArea& area) {
    const auto emit = [&](const std::array<Point3, 4>& local, unsigned classes, float speedKmh,
                          bool bus, bool parking, float speedMultiplier = 1.f) {
        std::array<ct_reference_road::Vec3, 4> corners;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const Point3 p = local[i] * area.transform;
            corners[i] = {p.x, p.y, p.z};
        }
        output.push_back({corners, classes, (speedKmh / 3.6f) * speedMultiplier,
                          bus, parking, area.roadIndex, speedKmh, speedMultiplier});
    };
    const auto point = [](float x, float y) { return Point3(x, y, 0.f); };
    const auto rectangle = [&](float right, float left, float begin, float end) {
        return std::array{point(right, begin), point(right, end), point(left, end), point(left, begin)};
    };

    const float halfLength = area.length * .5f;
    const float halfWidth = area.width * .5f;
    if (area.kind == FleetServiceKind::BusStop) {
        const float reach = halfLength + area.width;
        const float outer = reach + halfWidth;
        const float direction = area.reverse ? -1.f : 1.f;
        const auto busStrip = [&](float right, float nearEnd, float farEnd) {
            if (area.reverse) std::swap(nearEnd, farEnd);
            emit(rectangle(direction * right, 0.f, nearEnd, farEnd), 2u, 20.f, true, false);
        };
        busStrip(area.width, -reach, reach);
        busStrip(halfWidth, reach, outer);
        busStrip(halfWidth, -outer, -reach);
        return;
    }

    emit(rectangle(halfWidth, -halfWidth, -halfLength, halfLength), 1u, 10.f, false, true);
    VisitParkingApproach(area.width,area.length,area.accessAngleDegrees,[&](Point3 r0,Point3 r1,Point3 l0,Point3 l1) {
        emit({r1,r0,l0,l1},1u,10.f,false,false,3.f);
    });
}

} // namespace ct
