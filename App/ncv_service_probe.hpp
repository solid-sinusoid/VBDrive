#pragma once
#include <voltbro/motors/bldc/vbdrive/ncv_snapshot.hpp>

namespace ncv {
template<class Transfer>
void probe(uint32_t* replies, Transfer transfer) {
    replies[0] = transfer(frame(0xfb));
    for (unsigned address = 7; address <= 25; ++address)
        replies[address - 6] = transfer((address << 10) | 0x201); // READ, table 17
    replies[20] = transfer(0x381); // EXIT clocks out the final response
}
}
