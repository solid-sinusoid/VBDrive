#!/usr/bin/env python3
"""Exercise production G4 receive handling with saturated hardware FIFOs."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]

def body(signature):
    start = g4.index(signature)
    pos = g4.index('{', start)
    depth, end = 1, pos + 1
    while depth:
        depth += (g4[end] == '{') - (g4[end] == '}')
        end += 1
    return g4[start:end]

prefix = r'''
#include <cassert>
#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <vector>
#define STM32G4 1
constexpr uint32_t TIM_SR_UIF=1;
constexpr uint32_t TIM_CR1_CEN=1;
struct Timer {uint32_t CNT=0,SR=0,CR1=0;} timer, capture_timer;
auto* TIM2=&timer;
[[maybe_unused]] auto* TIM3=&capture_timer;
constexpr uint32_t FDCAN_RX_FIFO0=0, FDCAN_RX_FIFO1=1;
constexpr uint32_t FDCAN_TSCC_TSS=3, FDCAN_TIMESTAMP_EXTERNAL=2;
constexpr int HAL_OK=0;
struct Fdcan {struct {uint32_t TSCC=0;} regs; decltype(regs)* Instance=&regs;} fdcan;
struct CanardFrame {uint32_t extended_can_id=0; unsigned payload_size=0; void* payload=nullptr;};
struct FDCAN_RxHeaderTypeDef {uint32_t Identifier=0,DataLength=0,RxTimestamp=0;};
unsigned pending[2]{},reads=0;
uint32_t stamp=321;
uint64_t time_us=0;
bool saturated=false,fail_read=false;
bool arrive_after_empty=false;
uint8_t tail=0xe0;
unsigned HAL_FDCAN_GetRxFifoFillLevel(void*,unsigned fifo) {
    const auto fill=pending[fifo];
    if(fifo==FDCAN_RX_FIFO1 && fill==0 && arrive_after_empty) {
        arrive_after_empty=false;
        ++pending[fifo];
        if(++timer.CNT==0) timer.SR|=TIM_SR_UIF;
    }
    return fill;
}
int HAL_FDCAN_GetRxMessage(void*,unsigned fifo,FDCAN_RxHeaderTypeDef* header,uint8_t* bytes) {
    if(fail_read || ++reads>16) return 1;
    --pending[fifo];
    header->Identifier=100+fifo;
    header->RxTimestamp=stamp;
    header->DataLength=1;bytes[0]=tail;
    if(saturated) ++pending[fifo];
    return HAL_OK;
}
struct G4CAN {
    Fdcan* handler=&fdcan;
    struct Utility {
        unsigned errors=0;
        void error_handler(){++errors;}
        uint64_t micros_64() const {return time_us;}
    } utilities;
    std::vector<unsigned> accepted;
    std::vector<bool> receipt_valid;
    std::vector<uint32_t> receipt_lower;
    bool sof_known=false;
    uint32_t sof_tick=0;
    RX_FIELDS
    RX_RECEIPT_METHODS
    void accept_rx_frame(const CanardFrame& frame){
        accepted.push_back(frame.extended_can_id);
        receipt_valid.push_back(rx_receipt_valid);
        receipt_lower.push_back(rx_received_after_tick);
        sof_known=received_after_tick(sof_tick, true);
    }
    unsigned dlc_to_len(unsigned dlc){return dlc;}
    bool read_frame(CanardFrame*,void*);
    bool read_frame_from_fifo(CanardFrame*,void*,uint32_t);
    void process_canard_rx(bool all=true);
};
'''
suffix = r'''
int main() {
    G4CAN g;
    // Critical messages must progress even with no regular traffic.
    pending[0]=0;pending[1]=3;g.process_canard_rx();
    assert((g.accepted==std::vector<unsigned>{101,101,101}));
    // Replenishing FIFOs must not starve the application main loop.
    g.accepted.clear();reads=0;pending[0]=3;pending[1]=3;saturated=true;
    g.process_canard_rx();
    assert((g.accepted==std::vector<unsigned>{101,101,101,100}));
    assert(pending[0]==3 && pending[1]==3);
    // Preserve the upstream single-frame API; prefer the critical FIFO.
    g.accepted.clear();reads=0;g.process_canard_rx(false);
    assert((g.accepted==std::vector<unsigned>{101}));
    g.accepted.clear();pending[1]=0;g.process_canard_rx(false);
    assert((g.accepted==std::vector<unsigned>{100}));
    // HAL failures must never deliver uninitialized or previous frame data.
    g.accepted.clear();fail_read=true;g.process_canard_rx(false);
    assert(g.accepted.empty() && g.utilities.errors==1);
    fail_read=false;saturated=false;pending[0]=pending[1]=0;
    g.process_canard_rx();assert(g.accepted.empty());
    pending[1]=1;reads=0;
    g.process_canard_rx();
    assert(g.rx_hardware_timestamp==321);
    // A nonempty FIFO at startup has no known lower arrival bound.
    G4CAN unknown;pending[1]=1;pending[0]=0;reads=0;
    unknown.process_canard_rx();
    assert(!unknown.receipt_valid.back());
    // Only an observed empty FIFO establishes a bound, not a drain invocation.
    G4CAN bounded;timer.CNT=100;pending[0]=pending[1]=0;
    bounded.process_canard_rx();
    timer.CNT=116;pending[1]=1;reads=0;
    bounded.process_canard_rx();
    assert(bounded.receipt_valid.back());
    assert(bounded.receipt_lower.back()==100);
    // A periodic stream may find one frame on every poll, yet fully drain it.
    // Future frames are newer than that observed empty FIFO, not the first poll.
    G4CAN cadence;timer.CNT=1000;pending[0]=pending[1]=0;reads=0;
    cadence.process_canard_rx();
    for(unsigned step=1;step<=12;++step) {
        timer.CNT=1000+step*50;pending[1]=1;reads=0;
        cadence.process_canard_rx();
        assert(cadence.receipt_valid.back());
        assert(timer.CNT-cadence.receipt_lower.back()==50 &&
               "A drained 200 Hz stream must retain a 5 ms age bound");
    }
    // The empty sample must date only future frames, even if one arrives
    // before the call returns and the timer has moved on.
    G4CAN arrival;timer.CNT=2000;pending[1]=0;
    arrival.process_canard_rx();
    timer.CNT=2050;pending[1]=1;reads=0;arrive_after_empty=true;
    arrival.process_canard_rx(false);
    assert(arrival.receipt_valid.back() && arrival.receipt_lower.back()==2000);
    assert(arrival.accepted.size()==1 && pending[1]==1 && timer.CNT==2051);
    arrival.process_canard_rx();
    assert(arrival.receipt_valid.back() && arrival.receipt_lower.back()==2050);
    // Continuously replenished traffic must not silently renew the bound.
    saturated=true;timer.CNT=1000;pending[1]=3;reads=0;
    bounded.process_canard_rx();
    assert(bounded.receipt_lower.back()==116);
    timer.CNT=10616;reads=0;bounded.process_canard_rx();
    assert(bounded.receipt_lower.back()==116);
    // Caller sees 1.05 s upper age; no modulo16 timestamp alias to 1.6 ms.
    assert(timer.CNT-bounded.receipt_lower.back()==10500);
    // Pending full timer wrap invalidates a previously known bound.
    timer.SR=TIM_SR_UIF;timer.CNT=4;reads=0;
    bounded.process_canard_rx();
    assert(!bounded.receipt_valid.back());
    timer.SR=0;reads=0;bounded.process_canard_rx();
    assert(!bounded.receipt_valid.back());
    saturated=false;pending[0]=pending[1]=0;timer.CNT=20;
    bounded.process_canard_rx();
    pending[1]=1;timer.CNT=22;reads=0;bounded.process_canard_rx();
    assert(bounded.receipt_valid.back() && bounded.receipt_lower.back()==20);
    tail=0x60;pending[1]=1;reads=0;bounded.process_canard_rx();
    assert(!bounded.receipt_valid.back()); // Last fragment cannot date the whole transfer.
    G4CAN rollover;timer.CNT=UINT32_MAX-1;pending[1]=0;tail=0xe0;
    rollover.process_canard_rx();
    timer.CNT=UINT32_MAX;pending[1]=1;reads=0;arrive_after_empty=true;
    rollover.process_canard_rx();
    assert(pending[1]==1 && timer.SR==TIM_SR_UIF);
    timer.SR=0; // The timer IRQ can clear the flag before the next poll.
    rollover.process_canard_rx();
    assert(!rollover.receipt_valid.back());

    fdcan.regs.TSCC=FDCAN_TIMESTAMP_EXTERNAL; capture_timer.CR1=TIM_CR1_CEN;
    auto clocks=[](uint32_t t2,uint32_t t3,uint64_t us) {
        timer.CNT=t2; capture_timer.CNT=t3; time_us=us;
    };
    auto pop=[](G4CAN& g,uint32_t sof) {
        stamp=sof;pending[1]=1;reads=0;g.process_canard_rx();
    };
    timer.SR=0; pending[0]=pending[1]=0;
    G4CAN busy;
    clocks(1000,10000,100000);busy.process_canard_rx();
    saturated=true;
    clocks(1400,10400,140000);pop(busy,10150);
    assert(busy.sof_known && busy.sof_tick==1149 &&
           "A queued frame must use its SOF, not the last empty FIFO");
    clocks(1490,10490,149000);pop(busy,10480);
    assert(busy.sof_known && busy.sof_tick==1479);
    assert(busy.receipt_lower.back()==1000 && "Legacy receipt stays unchanged");
    uint32_t outside=0;
    assert(!busy.received_after_tick(outside,true) && "Only valid within this frame's callback");

    G4CAN wrap16;
    pending[1]=0;clocks(2000,65530,200000);wrap16.process_canard_rx();
    clocks(2012,6,201200);pop(wrap16,65535);
    assert(wrap16.sof_known && wrap16.sof_tick==2004);
    // A second frame can have a small modulo age but have waited an entire turn.
    clocks(67548,6,6754800);pop(wrap16,5);
    assert(!wrap16.sof_known);
    pending[1]=0;wrap16.process_canard_rx();
    clocks(67550,8,6755000);pop(wrap16,7);
    assert(wrap16.sof_known && wrap16.sof_tick==67548);
    capture_timer.CR1=0; clocks(67552,8,6755200);pop(wrap16,7);
    assert(!wrap16.sof_known && wrap16.receipt_valid.back());
    capture_timer.CR1=TIM_CR1_CEN;
    fdcan.regs.TSCC=1;pop(wrap16,7);
    assert(!wrap16.sof_known);
    fdcan.regs.TSCC=FDCAN_TIMESTAMP_EXTERNAL;
    clocks(67554,10,6755400);pop(wrap16,9);
    assert(!wrap16.sof_known && "Returning to external mode needs a new FIFO epoch");
    pending[1]=0;wrap16.process_canard_rx();
    clocks(67556,12,6755600);pop(wrap16,11);
    assert(wrap16.sof_known);
    tail=0x60;pop(wrap16,11);
    assert(!wrap16.sof_known && "A final fragment cannot date a whole transfer");
    tail=0xe0;

    G4CAN stream;
    pending[1]=0;clocks(10,100,1000);stream.process_canard_rx();
    for (uint32_t t2=60;t2<80000;t2+=50) {
        clocks(t2,(t2+90)&65535U,t2*100U);
        pop(stream,(t2+88)&65535U);
        assert(stream.sof_known && stream.sof_tick==t2-3 &&
               "Fresh frames must keep proving the epoch if the FIFO never empties");
    }

    G4CAN old32;
    pending[1]=0;clocks(10,3,1000);old32.process_canard_rx();
    clocks(12,5,429496730800ULL);pop(old32,4);
    assert(!old32.sof_known && "TIM2 wrapping cannot make an old watermark recent");

    G4CAN blocked_irq;
    pending[1]=0;clocks(20,3,2000);blocked_irq.process_canard_rx();
    clocks(65558,5,2200);pop(blocked_irq,4);
    assert(!blocked_irq.sof_known && "A lost micros epoch cannot hide a full TIM3 wrap");
}
'''

for implementation in ('cyphal/providers/G4CAN.cpp', 'src/cyphal.cpp'):
    g4 = (root / 'Drivers/libcxxcanard' / implementation).read_text()
    header = (root / 'Drivers/libcxxcanard' / Path(implementation).with_suffix('.h')).read_text()
    header = header[header.index('class G4CAN :'):].split('HAL_StatusTypeDef apply_filter(', 1)[0]
    fields = header[header.index('uint32_t rx_hardware_timestamp'):header.index('bool read_frame_from_fifo(')]
    methods = header[header.index('bool received_after_tick('):header.rindex('};')]
    source = prefix.replace('RX_FIELDS', fields).replace('RX_RECEIPT_METHODS', methods.replace(' override', '')) + '\n'.join(body(signature) for signature in (
        'void G4CAN::process_canard_rx(',
        'bool G4CAN::read_frame(',
        'bool G4CAN::read_frame_from_fifo(',
    )) + suffix
    with tempfile.TemporaryDirectory(prefix='vbdrive-rx-') as directory:
        path = Path(directory)
        (path / 'test.cpp').write_text(source)
        subprocess.run(['c++', '-std=c++20', '-Wall', '-Wextra', '-Werror',
                        str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
        subprocess.run([str(path / 'test')], check=True)
print('PASS: FIFO priority, legacy receipt, SOF on busy FIFO, clock rollover, stalled clock and HAL errors')
