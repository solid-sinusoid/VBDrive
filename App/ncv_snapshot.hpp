#pragma once
#include <cstdint>
namespace ncv {
// ATM-8, seed FF before the leading zero byte (VBDrive position frame 000000D1).
constexpr uint32_t frame(uint32_t payload) {
    uint8_t crc = 0xff;
    for (int shift = 24; shift >= 0; shift -= 8) {
        crc ^= payload >> shift;
        for (int i = 0; i < 8; ++i)
            crc = (crc << 1) ^ ((crc & 0x80) ? 7 : 0);
    }
    return (payload << 8) | crc;
}

struct Snapshot {
    uint16_t words[36]{}; // RT 8 (failure flags), then memory 9..43.
    uint16_t error = 0;
    uint16_t programmed = 0;

    template<class Transfer>
    bool read(Transfer transfer) {
        // A response belongs to the preceding request. Finish with two
        // verified position responses before handing SPI back to the 16-bit poll.
        uint32_t previous = transfer(frame(0));
        uint32_t command = 0;
        bool restored = false;
        for (unsigned i = 0; i < 39; ++i) {
            const unsigned next = i == 0 ? 32 : i < 36 ? ((i + 8) << 2) | 1 : 0;
            const uint32_t rx = transfer(frame(next));
            const bool valid = frame(rx >> 8) == rx && ((rx >> 8) & 15) == (command & 3)
                && (((rx >> 12) - (previous >> 12)) & 15) == 1;
            if (!valid && !error) error = i + 1;
            if (i >= 1 && i <= 36) words[i - 1] = rx >> 16;
            if (i == 37) restored = valid;
            if (i == 38) restored &= valid;
            previous = rx;
            command = next;
        }
        return restored;
    }
};
}
