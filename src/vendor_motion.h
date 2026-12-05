#pragma once

#include "trace_sampling.h"

#include <max.h>
#include <array>
#include <cstddef>
#include <memory>
#include <span>
#include <vector>

namespace ct {

class LegacyMotion;
class RigCurves;

inline constexpr std::size_t kRigCurveChannelCount = 21;
inline constexpr std::size_t kRigCurveMaxSamples = 1'000'000;
inline constexpr std::size_t kRigCurveMaxBytes = kRigCurveChannelCount
    * (sizeof(std::uint32_t) + kRigCurveMaxSamples * (sizeof(float) + sizeof(std::int32_t)));

std::shared_ptr<const RigCurves> MakeRigCurves(const std::array<ScalarCurveReducer, kRigCurveChannelCount>& reducers);
std::shared_ptr<const RigCurves> DecodeRigCurves(std::vector<std::byte> bytes);
std::span<const std::byte> RigCurveBytes(const RigCurves& curves);
const LegacyMotion& RigCurveMotion(const RigCurves& curves);

std::shared_ptr<const LegacyMotion> DecodeLegacyMotion(std::span<const std::byte> chunk);
bool LegacyPose(const LegacyMotion& motion, TimeValue time, int index, const Matrix3& offset,
                const Point3 (&wheelPositions)[3], int axles, Matrix3& result);

} // namespace ct
