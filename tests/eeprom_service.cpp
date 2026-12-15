#include <cassert>
#include <cstring>
#include "../Service/eeprom.hpp"

struct Fake {
    uint8_t uid[12]{0x5e,0,0x22,0,2,0x50,0x52,0x46,0x31,0x30,0x30,0x20};
    uint8_t bytes[8768]{};
    uint32_t now = 0;
    int writes = 0, fail = -1;
    bool corrupt = false, write_error = false, readback_error = false;
    uint64_t nonce = 100;
    uint32_t millis() { return now; }
    uint64_t random_token() { return ++nonce; }
    bool read(uint16_t offset, uint8_t* out, uint16_t n) {
        assert(offset + n <= 8768);
        memcpy(out, bytes + offset, n);
        return fail < offset || fail >= offset + n;
    }
    bool restore_byte() {
        ++writes;
        bytes[0] = 0x67;
        if (corrupt) bytes[8767] ^= 1;
        if (readback_error) fail = 8767;
        return !write_error;
    }
};

int main() {
    static_assert(eeprom::approval_index(eeprom::approvals[0]) == 0);
    static_assert(eeprom::approval_index({eeprom::approvals[0].uid, "bad"}) == -1);
    static_assert(eeprom::approval_index({{}, eeprom::approvals[0].sha256}) == -1);
    Fake io;
    for (int i = 1; i < 8768; ++i) io.bytes[i] = i;
    io.bytes[0] = 0x67;
    uint8_t ref[8768];
    memcpy(ref, io.bytes, sizeof ref);
    io.bytes[0] = 0xa0;
    eeprom::Service<Fake, true> service{io, ref};
    eeprom::Service<Fake, false> reader{io};
    eeprom::Request q{'E','S',1,1,7,{},0,0,0,0};
    memcpy(q.uid, io.uid, 12);
    eeprom::Response r{};
    auto call = [&](auto& s, int op, int status, uint64_t token = 0) {
        q.op = op;
        ++q.seq;
        q.token = token;
        assert(s.handle(q, r));
        assert(!memcmp(&q, &r.header, 20) && r.header.status == status);
        assert((r.header.token != 0) == (status == 2));
        if (op != 2 || status) {
            assert(!r.header.offset && !r.header.length);
            for (auto v : r.data) assert(!v);
        }
        return r.header.token;
    };
    q.uid[0]++;
    assert(!service.handle(q, r));
    q.uid[0]--;
    q.version++;
    assert(!service.handle(q, r));
    q.version--;
    q.status = 1;
    call(service, 3, 0x80);
    q.status = 0;
    call(service, 99, 0x80);
    call(reader, 1, 1);
    call(reader, 3, 0x86);
    call(reader, 4, 0x86);
    q.length = 32;
    for (int i = 0; i < 8768; i += 32) {
        q.offset = i;
        call(reader, 2, 0);
        assert(r.header.offset == i && r.header.length == 32 && !memcmp(r.data, io.bytes+i, 32));
    }
    ++q.offset;
    call(reader, 2, 0x81);
    q.offset = 0;
    io.fail = 0;
    call(reader, 2, 0x82);
    q.length = 0;
    call(reader, 2, 0x81);
    call(service, 3, 0x82);
    io.fail = -1;
    io.uid[1] = q.uid[1] = 1;
    call(service, 3, 0x86);
    io.uid[1] = q.uid[1] = 0;
    call(service, 4, 0x84);
    io.bytes[8767]++;
    call(service, 3, 0x83);
    io.bytes[8767]--;
    auto token = call(service, 3, 2);
    --q.seq;
    call(service, 4, 0x84, token);
    token = call(service, 3, 2);
    eeprom::Service<Fake, true> restarted{io, ref};
    call(restarted, 4, 0x84, token);
    assert(call(service, 1, 2) == token);
    call(service, 4, 0x84, token+1);
    call(service, 4, 0x84, token);
    io.now = UINT32_MAX-5;
    token = call(service, 3, 2);
    io.now += 10000;
    call(service, 4, 0x84, token);
    token = call(service, 3, 2);
    io.bytes[400]++;
    call(service, 4, 0x83, token);
    io.bytes[400]--;
    token = call(service, 3, 2);
    io.fail = 8767;
    call(service, 4, 0x82, token);
    io.fail = -1;
    token = call(service, 3, 2);
    call(service, 5, 0);
    call(service, 4, 0x84, token);
    assert(!io.writes);
    token = call(service, 3, 2);
    call(service, 4, 4, token);
    assert(io.writes == 1 && !memcmp(io.bytes, ref, sizeof ref));
    call(service, 1, 4);
    call(service, 4, 0x84, token);
    call(service, 3, 3);
    assert(io.writes == 1);
    io.bytes[0] = 0xa0;
    io.corrupt = true;
    token = call(service, 3, 2);
    call(service, 4, 0x85, token);
    call(service, 4, 0x84, token);
    assert(io.writes == 2);
    io.bytes[8767] ^= 1;
    io.bytes[0] = 0xa0;
    io.corrupt = false;
    io.write_error = true;
    token = call(service, 3, 2);
    call(service, 4, 0x82, token);
    call(service, 3, 3);
    assert(io.writes == 3);
    io.bytes[0] = 0xa0;
    io.write_error = false;
    io.readback_error = true;
    token = call(service, 3, 2);
    call(service, 4, 0x82, token);
    call(service, 4, 0x84, token);
    assert(io.writes == 4);
}
