#pragma once

#include "drive_signal.hpp"
#include "lane_driver.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>

namespace ct {

enum class FleetControlKind { Obstacle, SpeedLimiter, StopLine };

struct FleetControl {
    std::array<Matrix3,signalOffsets.size()> poses;
    float halfWidth, halfLength, speedKmh;
    FleetControlKind kind;
    std::optional<std::array<float,signalOffsets.size()>> speedKmhByLayer;
};

struct FleetActor {
    ct_lane_driver::ForecastPath path;
    float halfWidth, halfLength, speed;
    bool active;
};

// Rebuild once before running the frame's decisions. The queries read a stable snapshot.
class FleetInteractions {
public:
    explicit FleetInteractions(double metresPerUnit);
    void Rebuild(std::span<const FleetActor> actors, const DriveSignalLayers* signals = nullptr,
                 std::span<const FleetControl> controls = {});
    ct_lane_driver::Sample Query(size_t ownIndex, const Point3& front, const Point3& forward,
                                const ct_lane_driver::Probe& probe, float height) const;

private:
    enum class Effect { Collision, SpeedCap, StopLine, Signal };
    struct Record {
        Matrix3 inverse;
        Point3 forward;
        float halfWidth, halfLength, speedLimit;
        size_t owner;
        int depth;
        Effect effect;
    };

    void Add(const Matrix3& pose, float halfWidth, float halfLength, float limit,
             size_t owner, int depth, Effect effect);
    void Index(const Matrix3& transform, Record record);
    std::int64_t Cell(float coordinate) const;

    float cellSize_, kmhPerUnitPerSecond_;
    double cellsPerUnit_;
    std::vector<Record> records_;
    using LayerRecords=std::array<std::vector<size_t>,signalOffsets.size()>;
    std::unordered_map<std::uint64_t,LayerRecords> cells_;
    LayerRecords wideRecords_;
};

} // namespace ct
