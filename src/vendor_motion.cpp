#include "vendor_motion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

namespace ct {
namespace {

constexpr std::size_t bodyBasisChannel = 0;
constexpr std::size_t bodyPositionChannel = 9;
constexpr std::size_t suspensionChannel = 12;
constexpr std::size_t frontRollChannel = 18;
constexpr std::size_t rearRollChannel = 19;
constexpr std::size_t steeringChannel = 20;
using Channel = std::vector<TraceKey>;
constexpr auto countSize = sizeof(std::uint32_t);
constexpr auto keySize = sizeof(float) + sizeof(std::int32_t);

template<class T>
T Read(std::span<const std::byte>& input)
{
    T value;
    std::memcpy(&value, input.data(), sizeof(T));
    input = input.subspan(sizeof(T));
    return value;
}

template<class T>
void Write(std::span<std::byte>& output, T value)
{
    std::memcpy(output.data(), &value, sizeof(T));
    output = output.subspan(sizeof(T));
}

float Sample(const Channel& channel, TimeValue time)
{
    auto upper = std::lower_bound(channel.begin(), channel.end(), time,
        [](const TraceKey& key, TimeValue tick) { return key.tick < tick; });
    if (upper == channel.begin()) {
        if (time < upper->tick || channel.size() == 1) return upper->value;
        // The first key itself is evaluated on the first segment, just like interior keys.
        ++upper;
    }
    if (upper == channel.end())
        return channel.back().value;
    // Weight the keys before dividing to reproduce the stored cache's rounding.
    const auto& lower = *(upper - 1);
    const auto left = static_cast<float>(static_cast<std::int64_t>(upper->tick) - time);
    const auto right = static_cast<float>(static_cast<std::int64_t>(time) - lower.tick);
    const auto span = static_cast<float>(static_cast<std::int64_t>(upper->tick) - lower.tick);
    return (lower.value * left + upper->value * right) / span;
}

} // namespace

class LegacyMotion {
public:
    std::array<Channel, kRigCurveChannelCount> channels;
};

namespace {

std::shared_ptr<const LegacyMotion> DecodeMotion(std::span<const std::byte> chunk, std::size_t maxSamples)
{
    auto motion = std::make_shared<LegacyMotion>();
    for (auto& channel : motion->channels) {
        if (chunk.size() < countSize) return {};
        const auto count = Read<std::uint32_t>(chunk);
        if (!count || count > maxSamples || count > chunk.size() / keySize) return {};

        channel.reserve(count);
        for (std::uint32_t i = 0; i < count; ++i) {
            const auto value = Read<float>(chunk);
            const auto tick = Read<std::int32_t>(chunk);
            if (!std::isfinite(value) || (!channel.empty() && channel.back().tick >= tick)) return {};
            channel.push_back({value, tick});
        }
    }
    return chunk.empty() ? motion : nullptr;
}

} // namespace

class RigCurves {
public:
    std::vector<std::byte> bytes;
    std::shared_ptr<const LegacyMotion> motion;
};

std::shared_ptr<const RigCurves> DecodeRigCurves(std::vector<std::byte> bytes)
{
    if (bytes.size() > kRigCurveMaxBytes) return {};
    auto motion = DecodeMotion(bytes, kRigCurveMaxSamples);
    if (!motion) return {};
    return std::make_shared<RigCurves>(RigCurves{std::move(bytes), std::move(motion)});
}

std::shared_ptr<const RigCurves> MakeRigCurves(const std::array<ScalarCurveReducer, kRigCurveChannelCount>& reducers)
{
    std::size_t size = countSize * reducers.size();
    for (const auto& reducer : reducers) {
        const auto count = reducer.Keys().size();
        if (!count || count > kRigCurveMaxSamples) return {};
        size += count * keySize;
    }
    std::vector<std::byte> bytes(size);
    std::span<std::byte> output(bytes);
    for (const auto& reducer : reducers) {
        const auto& keys = reducer.Keys();
        Write(output, static_cast<std::uint32_t>(keys.size()));
        for (const auto& key : keys) {
            Write(output, key.value);
            Write(output, key.tick);
        }
    }
    return DecodeRigCurves(std::move(bytes));
}

std::span<const std::byte> RigCurveBytes(const RigCurves& curves) { return curves.bytes; }
const LegacyMotion& RigCurveMotion(const RigCurves& curves) { return *curves.motion; }

std::shared_ptr<const LegacyMotion> DecodeLegacyMotion(std::span<const std::byte> chunk)
{
    return DecodeMotion(chunk, std::numeric_limits<std::uint32_t>::max());
}

bool LegacyPose(const LegacyMotion& motion, TimeValue time, int index, const Matrix3& offset,
                const Point3 (&wheelPositions)[3], int axles, Matrix3& result)
{
    if (index < 0 || index > 6 || (index != 0 && (index - 1) / 2 >= axles))
        return false;

    const auto sample = [&](std::size_t channel) { return Sample(motion.channels[channel], time); };
    const auto vector = [&](std::size_t channel) {
        return Point3(sample(channel), sample(channel + 1), sample(channel + 2));
    };

    Matrix3 body;
    for (int row = 0; row < 3; ++row)
        body.SetRow(row, vector(bodyBasisChannel + row * 3));
    body.SetTrans(vector(bodyPositionChannel));

    if (index == 0) {
        result = offset * body;
        return true;
    }

    const int wheel = index - 1;
    const int axle = wheel / 2;
    const bool front = axle == 0;
    const float spin = -sample(front ? frontRollChannel : rearRollChannel);
    const float steer = front ? -sample(steeringChannel) : 0.0f;

    // Spin about the wheel axle before applying steering. The wheel mesh's
    // own pivot and basis live in the controller offset.
    const float sx = std::sin(spin);
    const float cx = std::cos(spin);
    const float sz = std::sin(steer);
    const float cz = std::cos(steer);
    Matrix3 wheelPose;
    wheelPose.SetRow(0, Point3(cz, sz, 0.0f));
    wheelPose.SetRow(1, Point3(-cx * sz, cx * cz, sx));
    wheelPose.SetRow(2, Point3(sx * sz, -sx * cz, cx));

    Point3 center = wheelPositions[axle];
    if (wheel % 2 == 0)
        center.x = -center.x;
    center.z += sample(suspensionChannel + wheel);
    wheelPose.SetTrans(center);
    result = offset * (wheelPose * body);
    return true;
}

} // namespace ct
