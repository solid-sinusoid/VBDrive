#include "../App/ncv_snapshot.hpp"
#include <cassert>
#include <initializer_list>

int main() {
    // Known operational commands from VBDrive, including the service key (never sent).
    assert(ncv::frame(0) == 0xd1);
    assert(ncv::frame(0xfb) == 0xfb3e);
    assert(ncv::frame(0x35) == 0x355a);
    for (int corruption : {0, 7, 39}) {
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
        assert(restored == (corruption != 39));
        assert(count == 40 && pending == 0);
        assert(snapshot.words[0] == 32 && snapshot.words[1] == 37);
        assert(snapshot.words[5] == 53 && snapshot.words[35] == 173);
    }
}
