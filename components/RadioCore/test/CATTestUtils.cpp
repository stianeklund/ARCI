#include "include/CATTestUtils.h"
#include <cstdlib>
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace test_utils {

uint64_t arrayToUint64(const std::array<char, 12> &arr)
{
    const auto end_it = std::ranges::find(arr, '\0');
    const size_t length = std::distance(arr.begin(), end_it);
    if (length == 0) return 0;

    // Create null-terminated string
    char buffer[13];
    std::memcpy(buffer, arr.data(), length);
    buffer[length] = '\0';

    return static_cast<uint64_t>(std::atoll(buffer));
}

uint32_t arrayToUint32(const std::array<char, 12> &arr)
{
    const auto end = std::ranges::find(arr, '\0');
    size_t length = std::distance(arr.begin(), end);
    if (length == 0) return 0;

    // Create null-terminated string
    char buffer[13];
    std::memcpy(buffer, arr.data(), length);
    buffer[length] = '\0';

    return static_cast<uint32_t>(std::atol(buffer));
}

uint8_t arrayToUint8(const std::array<char, 9> &arr)
{
    const auto end_it = std::ranges::find(arr, '\0');
    const size_t length = std::distance(arr.begin(), end_it);
    if (length == 0) return 0;

    // Create null-terminated string
    char buffer[10];
    std::memcpy(buffer, arr.data(), length);
    buffer[length] = '\0';

    return static_cast<uint8_t>(std::atoi(buffer));
}

std::string buildIFResponse(const uint64_t vfoAFrequency, const int32_t ritXitOffset, const bool ritOn,
                            const bool xitOn, int memoryChannel, const bool isTx, const int mode, const bool split,
                            const int toneEnabled, const int toneNumber)
{
    std::string ifResponse;
    ifResponse.reserve(40);

    ifResponse = "IF";

    char freqBuf[12];
    std::snprintf(freqBuf, sizeof(freqBuf), "%011llu", static_cast<unsigned long long>(vfoAFrequency));
    ifResponse += freqBuf;

    ifResponse += "     ";

    char offsetBuf[6];
    if (ritXitOffset >= 0) {
        const int32_t clampedOffset = std::min(ritXitOffset, static_cast<int32_t>(9999));
        std::snprintf(offsetBuf, sizeof(offsetBuf), " %04d", static_cast<int>(clampedOffset));
    } else {
        const int32_t clampedOffset = std::max(ritXitOffset, static_cast<int32_t>(-9999));
        std::snprintf(offsetBuf, sizeof(offsetBuf), "-%04d", static_cast<int>(-clampedOffset));
    }
    ifResponse += offsetBuf;

    ifResponse += ritOn ? '1' : '0';
    ifResponse += xitOn ? '1' : '0';

    char memBuf[4];
    if (memoryChannel < 0) memoryChannel = 22;
    memoryChannel = std::min(memoryChannel, 999); // IF P6+P7: three-digit memory channel
    std::snprintf(memBuf, sizeof(memBuf), "%03d", memoryChannel);
    ifResponse += memBuf;

    ifResponse += isTx ? '1' : '0';

    char modeBuf[4];
    std::snprintf(modeBuf, sizeof(modeBuf), "%d", mode);
    ifResponse += modeBuf;

    ifResponse += '0';
    ifResponse += '0';
    ifResponse += split ? '1' : '0';

    char toneEnabledBuf[4];
    std::snprintf(toneEnabledBuf, sizeof(toneEnabledBuf), "%d", toneEnabled);
    ifResponse += toneEnabledBuf;

    char toneNumBuf[3];
    std::snprintf(toneNumBuf, sizeof(toneNumBuf), "%02d", toneNumber);
    ifResponse += toneNumBuf;

    ifResponse += '0';
    ifResponse += ';';

    return ifResponse;
}

} // namespace test_utils
