#pragma once

#include <cstdint>
#include <cstring>
#include <array>
#include <string_view>

namespace eeprom {
constexpr unsigned size = 8768;
struct Approval {
    std::array<uint8_t, 12> uid;
    std::string_view sha256;
};
constexpr Approval approvals[] = {
    {{0x5e,0,0x22,0,2,0x50,0x52,0x46,0x31,0x30,0x30,0x20},
     "ceaaa3eb6cf7d62c11265df83397ce8fdc013836c0ef4b5cc420967fbbeaafba"}
};

consteval int approval_index(Approval candidate) {
    int i = 0;
    for (auto& pair : approvals) {
        if (pair.uid == candidate.uid && pair.sha256 == candidate.sha256) return i;
        ++i;
    }
    return -1;
}

enum Op : uint8_t { Status = 1, Read, Prepare, Confirm, Reset };
enum Result : uint8_t {
    Ok, ReadOnly, Ready, AlreadyValid, Repaired,
    BadRequest = 0x80, RangeError, I2cError, ReferenceMismatch, NotArmed, VerifyFailed, WriteDisabled
};

// Both STM32G431 and the host tests use little-endian wire order.
struct Request {
    uint8_t magic0, magic1, version, op;
    uint32_t seq;
    uint8_t uid[12];
    uint16_t offset;
    uint8_t length, status;
    uint64_t token;
};
struct Response {
    Request header;
    uint8_t data[32];
};
static_assert(sizeof(Request) == 32 && sizeof(Response) == 64);

template<class IO, bool repair, int index = 0>
class Service {
    static constexpr auto target = approvals[index].uid;
    IO& io;
    const uint8_t* reference;
    Result state;
    uint64_t token = 0;
    uint32_t armed_at = 0, armed_seq = 0;

    Result inspect() {
        uint8_t block[128];
        uint8_t first = 0;
        for (unsigned i = 0; i < size; i += sizeof block) {
            const unsigned n = size-i < sizeof block ? size-i : sizeof block;
            if (!io.read(i, block, n)) return I2cError;
            if (!i) {
                first = block[0];
                if (first != 0xa0 && first != 0x67) return ReferenceMismatch;
                block[0] = 0x67;
            }
            if (memcmp(block, reference+i, n)) return ReferenceMismatch;
        }
        return first == 0x67 ? AlreadyValid : Ready;
    }

    Result execute(const Request& q, Response& r) {
        if (q.status || (q.op != Confirm && q.token) ||
            (q.op != Read && (q.offset || q.length))) {
            if (state == Ready) state = NotArmed;
            return BadRequest;
        }
        if (q.op == Status) return state;
        if (q.op == Reset) {
            if (state == Ready) state = NotArmed;
            return Ok;
        }
        if (q.op == Read) {
            if (!q.length || q.length > sizeof r.data || q.offset + q.length > size)
                return RangeError;
            if (!io.read(q.offset, r.data, q.length)) {
                memset(r.data, 0, sizeof r.data);
                state = I2cError;
                return state;
            }
            r.header.offset = q.offset;
            r.header.length = q.length;
            return Ok;
        }
        if (q.op != Prepare && q.op != Confirm) return BadRequest;
        if constexpr (!repair) {
            return WriteDisabled;
        } else {
            if (memcmp(io.uid, target.data(), target.size())) return WriteDisabled;
            if (q.op == Prepare) {
                state = inspect();
                if (state == Ready) {
                    token = io.random_token();
                    if (!token) state = NotArmed;
                    armed_at = io.millis();
                    armed_seq = q.seq;
                }
                return state;
            }
            if (state != Ready) return NotArmed;
            state = NotArmed; // Consume before any I/O, including a failed attempt.
            if (q.seq == armed_seq || q.token != token) return state;
            const auto before = inspect();
            if (before != Ready) return state = before;
            if (!io.restore_byte()) return state = I2cError;
            const auto after = inspect();
            return state = after == AlreadyValid ? Repaired : after == I2cError ? I2cError : VerifyFailed;
        }
    }

public:
    explicit Service(IO& device) requires (!repair)
        : io(device), reference(nullptr), state(ReadOnly) {}
    Service(IO& device, const uint8_t (&ref)[size]) requires repair
        : io(device), reference(ref),
          state(memcmp(io.uid, target.data(), target.size()) ? ReadOnly : Ok) {}

    void expire() {
        if (state == Ready && io.millis() - armed_at >= 10000U) state = NotArmed;
    }

    bool handle(const Request& q, Response& r) {
        if (q.magic0 != 'E' || q.magic1 != 'S' || q.version != 1 ||
            memcmp(q.uid, io.uid, sizeof q.uid)) return false;
        expire();
        r = {};
        r.header = q;
        r.header.offset = r.header.length = 0;
        r.header.status = execute(q, r);
        r.header.token = r.header.status == Ready ? token : 0;
        return true;
    }
};
}
