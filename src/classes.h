#pragma once

#include <max.h>
#include <iparamb2.h>

#include <cstdint>
#include <memory>
#include <vector>

class RandGenerator;

namespace ct {

enum class Kind {
    None, Road, Cross, Vehicle, BusStop, Parking, StopLine, Obstacle,
    SpeedLimiter, TrafficLight, Part
};

namespace road {
enum : ParamID { Shift, LaneWidth, Forward, Backward, Reverse, Speed, EnabledClasses };
}
namespace cross {
enum : ParamID { Left, Right, Speed };
}
namespace vehicle {
enum : ParamID { Length, Width, Height, Acceleration, Maneuverability, Speed, Rigidity,
                 Type, AxleCount, WheelSize, WheelPosition, StopTime };
}
namespace helper {
enum : ParamID { Width, Length };
enum : ParamID { Reverse = 2, AccessAngle = 2, Speed = 2, SignalMode = 2,
                 SignalPeriod, SignalDiagram, SignalInput };
}
namespace part {
enum : ParamID { Rig, Index, Offset };
}

void SetClassModule(HINSTANCE module);
int ClassCount();
ClassDesc* ClassAt(int index);
Class_ID ClassId(Kind kind);
SClass_ID SuperClass(Kind kind);
Kind KindOf(Animatable* object);
IParamBlock2* Params(Animatable* object);
ReferenceTarget* Create(Kind kind);
bool SignalGreenAt(IParamBlock2* block, TimeValue t);
void ControlFootprint(Kind kind, float width, float length, Point3& localCenter,
                      float& fullWidth, float& fullLength);

struct PartInfo {
    INode* rig = nullptr;
    int index = 0;
    Matrix3 rest;
    Matrix3 offset;
    bool usesOriginalMotion=false;
    bool nativeOffsets=false;
    bool useOwnerOffsets=false;
};

bool ReadPart(INode* node, PartInfo& result);
Control* NewPartController(INode* rig, int index, const Matrix3& storedOffset, bool nativeOffsets=true);
bool ArchivedPose(INode* rig, TimeValue t, Matrix3& world);

struct DriveActorState;
RandGenerator& UtilityTraceRandom();
bool ReadRigActorState(INode* rig, DriveActorState& state);
void StoreRigActorState(INode* rig, const DriveActorState& state);

class RigCurves;
using PreparedRigCurves = std::shared_ptr<const RigCurves>;
bool SetRigCurves(INode* rig, PreparedRigCurves curves, bool nativeOffsets);
bool ClearRigMotion(INode* rig);
bool UseRigCurves(INode* boundNode);

struct FallbackMotion {
    PreparedRigCurves curves;
    TimeValue start = 0;
    TimeValue step = 0;
    uint32_t count = 0;
    Point3 wheels[3] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
    Point3 bindingWheels[3] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
    bool nativeOffsets = false;
};

bool SetFallbackMotion(INode* rig, FallbackMotion motion);
bool SetRigNodeSetup(INode* rig, bool nativeOffsets);
bool RigUsesNativeOffsets(INode* rig);

struct Motion {
    TimeValue start = 0;
    TimeValue step = 0;
    std::vector<Matrix3> world;
};

using PreparedMotion = std::shared_ptr<const Motion>;
bool MotionRangeFits(TimeValue start, TimeValue step, size_t count);
bool SetPartMotion(INode* node, PreparedMotion motion, const PartInfo* expected = nullptr);

} // namespace ct
