// Keep the test assertions active in Release builds.
#undef NDEBUG
#include "part_cache.h"

#include <cassert>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <span>
#include <vector>

using namespace ct::part_cache;

namespace {

using Bytes = std::vector<std::byte>;

Bytes Encode(uint32_t version, std::span<const Rows> rows) {
    Bytes bytes;
    const bool encoded = WritePayload(version, static_cast<uint32_t>(rows.size()),
        [&](uint32_t i) { return rows[i]; }, [&](const void* data, size_t size) {
            const auto* begin = static_cast<const std::byte*>(data);
            bytes.insert(bytes.end(), begin, begin + size);
            return true;
        });
    assert(encoded);
    return bytes;
}

bool Decode(uint32_t version, uint32_t count, std::span<const std::byte> bytes, std::vector<Rows>& rows) {
    return ReadPayload(version, count, bytes.size(), [&](void* dest, size_t size) {
        if (size > bytes.size()) return false;
        std::memcpy(dest, bytes.data(), size);
        bytes = bytes.subspan(size);
        return true;
    }, [&](const Rows& row) { rows.push_back(row); });
}

uint32_t Select(std::span<const Rows> rows) {
    return VersionFor(static_cast<uint32_t>(rows.size()), [&](uint32_t i) { return rows[i]; });
}

void CheckRoundTrip(uint32_t version, std::span<const Rows> rows, std::span<const std::byte> bytes) {
    std::vector<Rows> decoded;
    assert(Decode(version, static_cast<uint32_t>(rows.size()), bytes, decoded));
    assert(decoded.size() == rows.size());
    assert(rows.empty() || !std::memcmp(decoded.data(), rows.data(), rows.size_bytes()));
}

void CheckEdgeCases() {
    const Rows zeros{};
    Rows sign = zeros;
    sign[3] = -0.0f;
    Rows full;
    full.fill(1.0f);
    Rows near = full;
    near[11] = 0.0f;

    const std::array samples{zeros, zeros, sign, full, full, full, zeros};
    assert(Select(samples) == kDeltaVersion);
    assert(Select(std::array{zeros, full}) == kRawVersion);
    assert(Select(std::array{full, zeros, near}) == kRawVersion); // Actual byte count ties.
    assert(Select(std::array<Rows, 1>{zeros}) == kRawVersion);
    assert(Select({}) == kRawVersion);
    CheckRoundTrip(kRawVersion, {}, {});
    CheckRoundTrip(kRawVersion, samples, Encode(kRawVersion, samples));

    const auto count = static_cast<uint32_t>(samples.size());
    const Bytes delta = Encode(kDeltaVersion, samples);
    assert(delta.size() < sizeof(samples));
    CheckRoundTrip(kDeltaVersion, samples, delta);
    std::vector<Rows> decoded;
    assert(!Decode(3, count, delta, decoded));
    assert(!Decode(kRawVersion, count, std::span(delta).first(delta.size() - 1), decoded));
    assert(!Decode(kDeltaVersion, count, std::span(delta).first(delta.size() - 4), decoded));
    Bytes broken = delta;
    broken.resize(broken.size() + 4);
    assert(!Decode(kDeltaVersion, count, broken, decoded));
    broken = delta;
    broken[sizeof(Rows) + 1] = std::byte{0x80};
    assert(!Decode(kDeltaVersion, count, broken, decoded));
    broken = delta;
    const float infinity = std::numeric_limits<float>::infinity();
    std::memcpy(broken.data(), &infinity, sizeof(infinity));
    assert(!Decode(kDeltaVersion, count, broken, decoded));
    std::cout << "Signed zero, full masks, raw fallback and malformed payloads passed\n";
}

template<typename T>
T ReadAt(std::span<const std::byte> data, size_t offset) {
    T value;
    std::memcpy(&value, data.data() + offset, sizeof(T));
    return value;
}

// For scene evidence, pass the uncompressed Scene stream extracted from a MAX
// file with `7z e -so scene.max Scene` (capture stdout as bytes).
void CheckScene(const char* path) {
    std::ifstream input(path, std::ios::binary);
    assert(input.is_open());
    const std::vector<char> storage((std::istreambuf_iterator<char>(input)), {});
    const auto data = std::as_bytes(std::span(storage));
    constexpr size_t headerBytes = 26; // Max chunk ID and length, followed by the cache header.
    size_t clips = 0;
    size_t compressed = 0;
    uint64_t samples = 0;
    uint64_t actual = 0;
    uint64_t chosen = 0;
    for (size_t offset = 0; offset + headerBytes <= data.size(); ++offset) {
        if (ReadAt<uint16_t>(data, offset) != 0x5440) continue;
        const uint32_t length = ReadAt<uint32_t>(data, offset + 2);
        if (length < headerBytes || length > data.size() - offset) continue;
        const uint32_t version = ReadAt<uint32_t>(data, offset + 6);
        const uint32_t flags = ReadAt<uint32_t>(data, offset + 10);
        const int32_t start = ReadAt<int32_t>(data, offset + 14);
        const int32_t step = ReadAt<int32_t>(data, offset + 18);
        const uint32_t count = ReadAt<uint32_t>(data, offset + 22);
        if (flags > 3 || !count || step <= 0
            || (std::numeric_limits<int32_t>::max() - static_cast<int64_t>(start)) / step < count - 1
            || !PayloadLengthFits(version, count, length - headerBytes)) continue;

        std::vector<Rows> rows;
        assert(Decode(version, count, data.subspan(offset + headerBytes, length - headerBytes), rows));
        const uint32_t candidateVersion = Select(rows);
        const Bytes encoded = Encode(candidateVersion, rows);
        CheckRoundTrip(candidateVersion, rows, encoded);
        assert(encoded.size() <= rows.size() * sizeof(Rows));
        ++clips;
        if (version == kDeltaVersion) ++compressed;
        samples += count;
        actual += length - headerBytes;
        chosen += encoded.size();
        offset += length - 1;
    }
    assert(clips > 0);
    std::cout << path << "\n" << clips << " caches (" << compressed << " on-disk v2), " << samples
        << " samples: " << samples * sizeof(Rows) << " raw bytes, " << actual << " actual bytes, "
        << chosen << " selected encoding bytes\n";
}

} // namespace

int main(int argc, char** argv) {
    CheckEdgeCases();
    for (int i = 1; i < argc; ++i) CheckScene(argv[i]);
}
