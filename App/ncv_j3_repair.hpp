#pragma once

// Maintenance image only. Match the complete readback from J3, not just its fault bit.
struct J3Repair : InductiveSensor {
    using InductiveSensor::InductiveSensor;

    [[gnu::cold]] bool repair(ncv::Snapshot& data, const volatile uint32_t* uid, bool pwm_active) {
        if (pwm_active || uid[0] != 0x0040001e || uid[1] != 0x36305006 || uid[2] != 0x20363355)
            return false;
        auto matches = [&](uint16_t cal, uint16_t pos, uint16_t flags) {
            if (data.error || data.replies[2] >> 16 != flags || !data.matches_profile() ||
                data.memory(7) != cal || data.memory(12) != pos) return false;
            for (unsigned a = 21; a <= 43; ++a) {
                unsigned expected = a == 21 || a == 30 ? 8412 : a == 39 ? 2866 : 0;
                if (data.memory(a) != expected) return false;
            }
            return true;
        };
        if (!matches(0x0b32, 0x7400, 0x8000)) return false;
        if (!write_block(7, &ncv::crc_cal, 1) || !snapshot(data) ||
            !matches(ncv::crc_cal, 0x7400, 0x8000)) return false;
        return write_block(12, &ncv::crc_pos1, 1) && snapshot(data) &&
               matches(ncv::crc_cal, ncv::crc_pos1, 0);
    }
};
