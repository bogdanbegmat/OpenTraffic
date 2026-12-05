#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ct {

struct TraceKey {
    float value;
    std::int32_t tick;
};

// A streaming linear approximation of scalar observations in increasing tick order.
class ScalarCurveReducer {
public:
    explicit ScalarCurveReducer(float tolerance) : tolerance_(tolerance) {}

    void Add(TraceKey sample)
    {
        if (keys_.empty()) {
            keys_.push_back(sample);
        } else {
            auto [lower, upper] = AllowedSlopes(keys_.back(), sample);
            if (lower > lowerSlope_) lowerSlope_ = lower;
            if (upper < upperSlope_) upperSlope_ = upper;
            if (lowerSlope_ > upperSlope_) {
                if (previous_.tick > keys_.back().tick) keys_.push_back(previous_);
                auto [newLower, newUpper] = AllowedSlopes(keys_.back(), sample);
                lowerSlope_ = newLower;
                upperSlope_ = newUpper;
            }
        }
        previous_ = sample;
    }

    // Original curves hold their last emitted value. Newly rigged native vehicles
    // can retain the final observation when recording their complete motion.
    void Finish()
    {
        if (!keys_.empty() && previous_.tick>keys_.back().tick) keys_.push_back(previous_);
    }

    const std::vector<TraceKey>& Keys() const { return keys_; }

private:
    struct SlopeBounds {
        float lower;
        float upper;
    };

    SlopeBounds AllowedSlopes(TraceKey anchor, TraceKey sample) const
    {
        const auto ticks = static_cast<float>(std::int64_t(sample.tick) - anchor.tick);
        return {
            ((sample.value - tolerance_) - anchor.value) / ticks,
            ((sample.value + tolerance_) - anchor.value) / ticks,
        };
    }

    float tolerance_;
    float lowerSlope_ = -1'000'000.0f;
    float upperSlope_ = 1'000'000.0f;
    TraceKey previous_{};
    std::vector<TraceKey> keys_;
};

class TraceTicks {
public:
    TraceTicks(std::int32_t first, std::int32_t last, int ticksPerFrame)
        : first_(first), span_(std::int64_t(last) - first),
          frames_(ticksPerFrame > 0 ? span_ / ticksPerFrame : 0)
    {
    }

    std::size_t Count() const
    {
        return frames_ > 1 ? static_cast<std::size_t>(frames_ - 1) : 0;
    }

    // The sample index is zero-based and must be less than Count().
    std::int32_t At(std::size_t index) const
    {
        const double offset = static_cast<double>(index + 1) * static_cast<double>(span_)
            / static_cast<double>(frames_);
        return static_cast<std::int32_t>(static_cast<double>(first_) + offset + 0.5);
    }

private:
    std::int32_t first_;
    std::int64_t span_;
    std::int64_t frames_;
};

} // namespace ct
