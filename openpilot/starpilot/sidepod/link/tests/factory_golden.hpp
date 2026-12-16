// factory_golden.hpp - the golden factory record of POD_FACTORY_CAL.md section 5 (ppusb/factory/golden/record_golden.hex,
// podfac.record.golden_record()) for the C++ tests of both ends, and helpers that make variants of it. Test code only.
#ifndef PL_TESTS_FACTORY_GOLDEN_HPP
#define PL_TESTS_FACTORY_GOLDEN_HPP

#include <stdint.h>
#include <string.h>

#include <string>
#include <vector>

#include "../crc32.hpp"
#include "../podlink.h"

namespace pl_test {

// serial of the golden unit (the record carries it NUL padded to 24 bytes)
inline const char* golden_serial() { return "0123456789ABCDEF"; }

inline std::vector<uint8_t> golden_record() {
    static const char* const kHex =
        "5046435201002001303132333435363738394142434445460000000000000000"
        "424f4f54482d50312d523100bebafeca00000100400b1c6b01020100350cc401"
        "8007000500104c4400e04b440060704400901f44000000bdcdcc4c3c000080bb"
        "cdcc1c3a0000a3420000003e0000403f0000403ed20460030000803e000000bf"
        "0000503f8007000500004b4400f04a4400b06f44006020443333f3bc5839343c"
        "b37b72bbe02d103a0080a0420000103e0000503f0000503ea4045e03000080be"
        "000000bf0000503f00000000db0fc93f000000000000803d000000000000003d"
        "0000003e00001cc10000003f6f12833a6f1203bb6f12033a0000c03f8fc2f53c"
        "f000d007020208000cfeffff983a000000000000000000000000000003c96c10";
    std::vector<uint8_t> r;
    for (const char* p = kHex; *p; p += 2) {
        auto d = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
        r.push_back(static_cast<uint8_t>(d(p[0]) * 16 + d(p[1])));
    }
    return r;
}

inline void refresh_crc(std::vector<uint8_t>* r) {
    const uint32_t c = pl::crc32(r->data(), 284);
    memcpy(r->data() + 284, &c, 4);
}

// the golden record for another unit: serial replaced, crc recomputed
inline std::vector<uint8_t> record_for(const std::string& serial, uint8_t source = 1) {
    std::vector<uint8_t> r = golden_record();
    memset(r.data() + 8, 0, 24);
    memcpy(r.data() + 8, serial.data(), serial.size() < 24 ? serial.size() : 24);
    r[58] = source;
    refresh_crc(&r);
    return r;
}

}  // namespace pl_test
#endif
