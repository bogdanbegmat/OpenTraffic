#pragma once

#include <cstddef>
#include <cstdint>

// Coordinates and dimensions are metres, times seconds, speeds m/s and angles radians.
struct CtPoint { double x, y, z; };
inline bool ct_trace_size_fits(std::uint64_t vehicles, std::uint64_t samples, double seconds) {
    return vehicles && vehicles<=8'000 && samples && samples<=1'000'000 && vehicles*samples<=16'000'000 &&
           seconds>=0 && seconds<=86'400 && (seconds*40+samples)*vehicles<350'000'000;
}
enum : std::uint32_t { CT_CAR = 1, CT_BUS = 2, CT_TRUCK = 4 };
enum : std::uint32_t { CT_ROAD_REVERSE = 1, CT_ROAD_CLOSED = 2 };
enum : std::uint32_t { CT_TURN_LEFT = 1, CT_TURN_RIGHT = 2, CT_CROSS_CLOSED = 4 };
enum : std::uint32_t {
    CT_BUS_STOP = 1, CT_PARKING = 2, CT_STOP_LINE = 3,
    CT_OBSTACLE = 4, CT_SPEED_LIMIT = 5, CT_SIGNAL = 6
};
enum : std::uint32_t { CT_REVERSE_CONTROL = 1, CT_ANIMATED_SIGNAL = 2 };
enum : std::uint32_t { CT_DRIVING = 0, CT_WAITING = 1, CT_DWELLING = 2, CT_PARKED = 3 };

namespace ct_lane {
// The shifted spline divides forward and backward strips. Offsets are measured toward the original right.
constexpr double offset(double shift,double width,double units,bool reverse) {
    return shift+(reverse ? -units : units)*width;
}
constexpr int direction(int strip,bool reverse) {
    return (strip<0 ? -1 : 1)*(reverse ? -1 : 1);
}
}

struct CtRoad {
    std::uint32_t firstPoint, pointCount, forwardLanes, backwardLanes, classes, flags;
    double width, shift, speed;
};

struct CtCross {
    std::uint32_t firstPoint, pointCount, flags;
    double speed;
};

struct CtControl {
    CtPoint position, forward; // Local +Y in world space before applying reverse.
    double length, width, value, period; // value is speed limit or parking angle; period is signal cycle.
    std::uint32_t kind, flags, greenMask, firstSignalValue;
    // Signal bit zero is the first of 24 slots. Animated signals use one value per scene time.
};

struct CtVehicle {
    CtPoint position, forward;
    double length, width, height, acceleration, maneuverability, speed, dwell;
    std::uint32_t vehicleClass;
    CtPoint archivedPosition, archivedForward;
    std::uint32_t hasArchivedPose;
    double wheelbase = 0; // Zero means no authored axle geometry was supplied.
};

// CityTraffic steers the front axle. A rear tandem uses its axle midpoint.
constexpr double ct_axle_wheelbase(const double (&axleY)[3],int axles) {
    return axleY[0]-(axles==3 ? (axleY[1]+axleY[2])*.5 : axleY[1]);
}

struct CtScene {
    const CtPoint* points;
    std::uint32_t pointCount;
    const CtRoad* roads;
    std::uint32_t roadCount;
    const CtCross* crosses;
    std::uint32_t crossCount;
    const CtControl* controls;
    std::uint32_t controlCount;
    const CtVehicle* vehicles;
    std::uint32_t vehicleCount;
    const double* times;
    std::uint32_t timeCount;
    const double* signalValues;
    std::uint32_t signalValueCount, seed;
};

struct CtPose {
    CtPoint position, forward;
    double distance, speed, steering;
    std::uint32_t state;
};

#if defined(_WIN32) && defined(CT_EXPORT_DRIVING)
#define CT_DRIVING_API __declspec(dllexport)
#else
#define CT_DRIVING_API
#endif

// Pose order is sample-major. Return 0 on success, otherwise write a UTF-8 diagnostic if supplied.
extern "C" CT_DRIVING_API int ct_simulate(const CtScene* scene, CtPose* poses, std::size_t poseCapacity,
                                         char* error, std::size_t errorCapacity);
extern "C" CT_DRIVING_API int ct_simulate_progress(const CtScene* scene, CtPose* poses, std::size_t poseCapacity,
    char* error, std::size_t errorCapacity, int (*progress)(double fraction, void* context), void* context);
