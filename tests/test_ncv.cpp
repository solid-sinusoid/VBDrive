#include "../App/ncv_snapshot.hpp"
#include <cassert>
#include <initializer_list>

int main() {
    // Known operational commands from VBDrive, including the service key (never sent).
    assert(ncv::frame(0) == 0xd1);
    assert(ncv::frame(0xfb) == 0xfb3e);
    assert(ncv::frame(0x35) == 0x355a);
    assert(ncv::frame(0x0a02fe) == 0x0a02fe88); // NCV77320 datasheet example.
    for (int corruption : {0, 7, 41}) {
        ncv::Snapshot snapshot;
        unsigned count = 0, pending = 0;
        bool restored = snapshot.read([&](uint32_t tx) {
            assert((tx & 0x200) == 0); // No watchdog or service-mode entry.
            unsigned reply = ncv::frame((pending << 8) | ((count % 16) << 4) | (pending & 3));
            pending = tx >> 8;
            ++count;
            return corruption && count == unsigned(corruption + 1) ? reply ^ 1 : reply;
        });
        assert(snapshot.error == corruption);
        assert(restored == (corruption != 41));
        assert(count == 42 && pending == 0);
        assert(snapshot.replies[2] == ncv::frame(0x2020));
        assert(snapshot.replies[3] == ncv::frame(0x1d31));
        assert(snapshot.replies[9] == ncv::frame(0x3591));
        assert(snapshot.replies[39] == ncv::frame(0xad71));
    }
}
