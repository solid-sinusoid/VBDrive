#pragma once
#include <voltbro/motors/bldc/vbdrive/ncv_snapshot.hpp>

namespace ncv {
template<class Transfer>
void read_runtime(volatile uint32_t (&replies)[6], Transfer transfer) {
    // Position, fault flags, receiver and oscillator amplitudes, scale, gain.
    constexpr uint8_t address[]={8,1,4,5,10,0};
    transfer(frame(0));
    for (unsigned i=0; i<6; ++i) replies[i]=transfer(frame(address[i]<<2));
}

template<class Transfer>
void pack_passive(uint16_t* out, uint32_t ms, uint16_t rotor, bool pwm, Transfer transfer) {
    uint32_t frames[6];
    read_runtime(frames,transfer);
    out[0]=ms;
    out[1]=ms>>16;
    out[2]=rotor;
    out[3]=pwm;
    for (unsigned i=0; i<6; ++i) {
        out[4+2*i]=frames[i]>>16;
        out[5+2*i]=frames[i];
    }
}

template<class Transfer>
void probe(uint32_t* replies, Transfer transfer) {
    replies[0] = transfer(frame(0xfb));
    for (unsigned address = 7; address <= 25; ++address)
        replies[address - 6] = transfer((address << 10) | 0x201); // READ, table 17
    replies[20] = transfer(0x381); // EXIT clocks out the final response
}
}
