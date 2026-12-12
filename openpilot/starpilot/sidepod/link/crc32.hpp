// crc32.hpp - CRC-32 (zlib / IEEE 802.3 polynomial 0xEDB88320), reflected, init and final xor 0xFFFFFFFF.
// ARMv8 crc32 instructions when the compiler targets them (-march=armv8-a+crc), otherwise a table; same results.
#ifndef PL_CRC32_HPP
#define PL_CRC32_HPP

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__aarch64__) && defined(__ARM_FEATURE_CRC32)
#include <arm_acle.h>
#define PL_CRC32_HW 1
#else
#define PL_CRC32_HW 0
#endif

namespace pl {

namespace detail {
struct CrcTable {
    uint32_t t[256];
    constexpr CrcTable() : t() {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[i] = c;
        }
    }
};
inline constexpr CrcTable kCrcTable{};
}  // namespace detail

// Table implementation, always available (used as the reference in tests).
inline uint32_t crc32_table(uint32_t crc, const void* data, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    crc = ~crc;
    while (len--) crc = detail::kCrcTable.t[(crc ^ *p++) & 0xffu] ^ (crc >> 8);
    return ~crc;
}

// Continue a CRC: crc32(crc32(0, a), b) == crc32 of a followed by b. Start with crc = 0.
inline uint32_t crc32_update(uint32_t crc, const void* data, size_t len) {
#if PL_CRC32_HW
    const uint8_t* p = static_cast<const uint8_t*>(data);
    crc = ~crc;
    while (len >= 8) {
        uint64_t v;
        memcpy(&v, p, 8);
        crc = __crc32d(crc, v);
        p += 8;
        len -= 8;
    }
    while (len--) crc = __crc32b(crc, *p++);
    return ~crc;
#else
    return crc32_table(crc, data, len);
#endif
}

// CRC of a whole buffer.
inline uint32_t crc32(const void* data, size_t len) { return crc32_update(0, data, len); }

}  // namespace pl
#endif
