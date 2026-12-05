#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace ct::part_cache {

using Rows = std::array<float, 12>;
constexpr uint32_t kRawVersion = 1;
constexpr uint32_t kDeltaVersion = 2;
constexpr uint16_t kChannelMask = 0x0fff;
static_assert(sizeof(Rows) == 48 && std::numeric_limits<float>::is_iec559);
static_assert(std::endian::native == std::endian::little);

// V1 writes every row in full. V2 writes the first row in full, then a 16-bit
// change mask and the changed float words in channel order for each later row.
inline uint16_t ChangedChannels(const Rows& previous, const Rows& current) {
    uint16_t mask = 0;
    for (size_t channel = 0; channel < current.size(); ++channel) {
        if (std::bit_cast<uint32_t>(previous[channel]) != std::bit_cast<uint32_t>(current[channel])) {
            mask |= static_cast<uint16_t>(1u << channel);
        }
    }
    return mask;
}

inline size_t ChangedBytes(uint16_t mask) {
    return static_cast<size_t>(std::popcount(mask)) * sizeof(float);
}

inline bool Finite(const Rows& rows) {
    return std::all_of(rows.begin(), rows.end(), [](float value) { return std::isfinite(value); });
}

template<typename RowAt>
uint32_t VersionFor(uint32_t count, RowAt rowAt) {
    if (count < 2) return kRawVersion;
    const uint64_t rawSize = static_cast<uint64_t>(count) * sizeof(Rows);
    uint64_t deltaSize = sizeof(Rows);
    Rows previous = rowAt(0);
    for (uint32_t i = 1; i < count; ++i) {
        const Rows current = rowAt(i);
        deltaSize += sizeof(uint16_t) + ChangedBytes(ChangedChannels(previous, current));
        previous = current;
    }
    return deltaSize < rawSize ? kDeltaVersion : kRawVersion;
}

inline bool PayloadLengthFits(uint32_t version, uint32_t count, uint64_t size) {
    const uint64_t rawSize = static_cast<uint64_t>(count) * sizeof(Rows);
    if (version == kRawVersion) return size == rawSize;
    if (version != kDeltaVersion || count < 2) return false;
    const uint64_t minimum = sizeof(Rows) + static_cast<uint64_t>(count - 1) * sizeof(uint16_t);
    return size >= minimum && size < rawSize && (size - minimum) % sizeof(float) == 0;
}

template<typename RowAt, typename Write>
bool WritePayload(uint32_t version, uint32_t count, RowAt rowAt, Write write) {
    Rows previous{};
    for (uint32_t i = 0; i < count; ++i) {
        const Rows current = rowAt(i);
        if (!Finite(current)) return false;
        if (i == 0 || version == kRawVersion) {
            if (!write(current.data(), sizeof(Rows))) return false;
        } else {
            const uint16_t mask = ChangedChannels(previous, current);
            Rows changed;
            size_t index = 0;
            for (size_t channel = 0; channel < current.size(); ++channel) {
                if (mask & (1u << channel)) changed[index++] = current[channel];
            }
            if (!write(&mask, sizeof(mask)) || (index && !write(changed.data(), index * sizeof(float)))) return false;
        }
        previous = current;
    }
    return true;
}

template<typename Read, typename Consume>
bool ReadPayload(uint32_t version, uint32_t count, uint64_t size, Read read, Consume consume) {
    if (!PayloadLengthFits(version, count, size)) return false;
    const auto readWithin = [&](void* dest, size_t bytes) {
        if (bytes > size || (bytes && !read(dest, bytes))) return false;
        size -= bytes;
        return true;
    };
    Rows rows{};
    for (uint32_t i = 0; i < count; ++i) {
        if (i == 0 || version == kRawVersion) {
            if (!readWithin(rows.data(), sizeof(Rows))) return false;
        } else {
            uint16_t mask = 0;
            Rows changed;
            if (!readWithin(&mask, sizeof(mask)) || (mask & ~kChannelMask)
                || !readWithin(changed.data(), ChangedBytes(mask))) return false;
            size_t index = 0;
            for (size_t channel = 0; channel < rows.size(); ++channel) {
                if (mask & (1u << channel)) rows[channel] = changed[index++];
            }
        }
        if (!Finite(rows)) return false;
        consume(rows);
    }
    return size == 0;
}

} // namespace ct::part_cache
