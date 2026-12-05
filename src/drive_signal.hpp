#pragma once

#include <geom/matrix3.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace ct {

struct DriveSignal {
    Matrix3 inverse;
    Point3 forward;
    float halfWidth, halfLength, speedLimit;
    Matrix3 transform;
};

// Forecast times in Max ticks, relative to the current physics sample.
inline constexpr std::array<int,8> signalOffsets{0,525,1155,1890,2730,3675,4725,5880};
using DriveSignalLayers = std::array<std::vector<DriveSignal>,signalOffsets.size()>;

inline int SignalForecastTime(int tick, size_t depth) {
    const double sample = float(tick) + float(signalOffsets[depth]);
    return int(std::clamp(sample,double(std::numeric_limits<int>::min()),double(std::numeric_limits<int>::max())));
}

inline DriveSignal MakeDriveSignal(const Matrix3& transform, float halfWidth, float halfLength,
                                  bool green, size_t depth, float kmhPerUnitPerSecond) {
    Matrix3 inverse = transform;
    inverse.SetRow(2,Point3(0.f,0.f,1.f));
    inverse.Invert();
    const float limit = (green ? 1.e7f : 0.f) + (float(depth)*10.f)/kmhPerUnitPerSecond;
    return {inverse,transform.GetRow(1),halfWidth,halfLength,limit,transform};
}

inline float SignalLimit(const DriveSignalLayers& signals, const Point3& front, const Point3& forward,
                         const Point3& probe, int depth, float height, float limit) {
    for (int layer=std::max(0,depth-2); layer<=depth; ++layer) {
        for (const auto& signal : signals[layer]) {
            if (limit <= signal.speedLimit) continue;
            const Point3 local = probe * signal.inverse;
            if (std::abs(local.x) <= signal.halfWidth && std::abs(local.y) <= signal.halfLength &&
                std::abs(local.z) <= height && (forward % signal.forward) > .3f &&
                (front * signal.inverse).y < signal.halfLength)
                limit = signal.speedLimit;
        }
    }
    return limit;
}

} // namespace ct
