#!/usr/bin/env python3
"""Production Servo handler + command dispatcher + real watchdog, no hardware."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
interface = (root / "App/communications/cyphal/interface.hpp").read_text()
state = (root / "App/state_manager/state_manager.cpp").read_text()
app = (root / "App/app.cpp").read_text()


def function(text, signature):
    start = text.index(signature)
    opening = text.index("{", start)
    depth, end = 1, opening + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


source = r'''
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <libcanard/canard.h>
#include <voltbro/foc/Servo_1_0.h>
#include "foc_cycle_sync.hpp"
#define CRITICAL_SECTION(code) { code }
#define VBDRIVE_PROFILE_RESULT(kind, accepted)
#define VBDRIVE_PROFILE_HANDLER(stats)
struct Timer { uint32_t CNT=1000, SR=0; } timer;
Timer* TIM2=&timer;
constexpr uint32_t TIM_SR_UIF=1;
struct ImmediateTimerSnapshot { uint32_t tick; bool wrap_pending; };
FocCycleSync foc_cycle_sync{SyncMode::Immediate};
void reset_foc_cycle_session() { foc_cycle_sync.reset_session(); }
struct Sink {
    uint32_t tick=1000;
    bool known=true;
    bool distinct_sof=false;
    uint32_t sof_tick=0;
    bool received_after_tick(uint32_t& out, bool hardware=false) {
        out=hardware && distinct_sof ? sof_tick : tick;
        return known;
    }
} sink;
auto get_interface() { return &sink; }
enum class VBDriveStatus { NOMINAL, COOLING_DOWN };
struct Motor {
    bool on=true, valid=true;
    unsigned accepted=0;
    float target=0;
    VBDriveStatus status=VBDriveStatus::NOMINAL;
    bool is_on() const { return on; }
    bool holding=false;
    bool startup_hold_current() const {return on && holding;}
    bool startup_servo(uint8_t type,float value,bool indexed,uint8_t) {
        return holding && type==7 && value==0 && !indexed;
    }
    VBDriveStatus get_status() const { return status; }
    bool set_servo_command(uint8_t type,float value,bool,uint8_t) {
        if (!valid || type>6 || !std::isfinite(value)) return false;
        ++accepted; target=value; return true;
    }
} motor;
auto get_motor() { return &motor; }
struct Manager { bool running=true; bool is_app_running() const { return running; } } manager;
auto& get_app_manager() { return manager; }
unsigned errors=0;
void record_invalid_command() { ++errors; }
using InterfacePtr=int;
template<class T> struct AbstractSubscription {
    AbstractSubscription(int,CanardPortID) {}
    virtual void handler(const T&,CanardRxTransfer*)=0;
    virtual void accept(CanardRxTransfer* transfer) {
        T msg{}; size_t size=transfer->payload_size;
        if(voltbro_foc_Servo_1_0_deserialize_(&msg,static_cast<const uint8_t*>(transfer->payload),&size)>=0)
            handler(msg,transfer);
    }
};
'''
source += function(app, "ImmediateTimerSnapshot immediate_timer_snapshot(")
source += function(state, "bool apply_servo_command(")
source += interface[interface.index("class ServoSub:"):interface.index("// NOTE: underlying CanardRxSubscriptions")]
source += r'''
int main() {
    ServoSub servo(0,3413);
    auto reset=[] {
        motor=Motor{}; manager.running=true; errors=0;
        sink=Sink{}; timer=Timer{};
        foc_cycle_sync.set_mode(SyncMode::Immediate);
        foc_cycle_sync.start_immediate_watchdog(999);
    };
    auto send=[&](uint8_t sender=42,float value=.25f,bool index=false,uint8_t type=3) {
        voltbro_foc_Servo_1_0 msg{};
        msg.control_type=type; msg.set_point_value=value;
        msg.command_idx.count=index ? 1 : 0; msg.command_idx.elements[0]=17;
        uint8_t data[voltbro_foc_Servo_1_0_SERIALIZATION_BUFFER_SIZE_BYTES_]{};
        size_t n=sizeof(data); assert(voltbro_foc_Servo_1_0_serialize_(&msg,data,&n)==0);
        CanardRxTransfer transfer{}; transfer.metadata.remote_node_id=sender;
        transfer.payload=data; transfer.payload_size=n;
        servo.accept(&transfer);
    };
    reset(); motor.holding=true; timer.CNT=sink.tick=1400; send(42,0,false,7);
    assert(!foc_cycle_sync.immediate_watchdog_expired(1899,false));
    timer.CNT=sink.tick=1500; send(42,0,true,7);
    assert(foc_cycle_sync.immediate_watchdog_expired(1900,false));
    reset(); send();
    assert(motor.accepted==1 && motor.target==.25f);
    assert(!foc_cycle_sync.immediate_watchdog_expired(1499,false));
    assert(foc_cycle_sync.immediate_watchdog_expired(1500,false) &&
           "Accepted Servo must retain a live command-loss deadline");

    reset(); timer.CNT=sink.tick=1400; send(42,.25f,true);
    assert(motor.accepted==1);
    assert(!foc_cycle_sync.immediate_watchdog_expired(1899,false));
    assert(foc_cycle_sync.immediate_watchdog_expired(1900,false));

    reset(); send(); timer.CNT=sink.tick=1490; send();
    assert(motor.accepted==2);
    assert(!foc_cycle_sync.immediate_watchdog_expired(1989,false));
    assert(foc_cycle_sync.immediate_watchdog_expired(1990,false));

    // The FIFO lower bound is still 1000. The new frame at 1490 must
    // extend exactly from its SOF bound, not from that old FIFO observation.
    reset(); foc_cycle_sync.start_immediate_watchdog(1000);
    timer.CNT=1495; sink.distinct_sof=true; sink.sof_tick=1490; send();
    assert(motor.accepted==1);
    assert(!foc_cycle_sync.immediate_watchdog_expired(1989,false) &&
           "Busy FIFO must not expire the watchdog at the old lower bound");
    assert(foc_cycle_sync.immediate_watchdog_expired(1990,false));

    // A newly processed but already 50 ms old frame must not apply before
    // the (still live) current deadline, and cannot replace that deadline.
    reset(); foc_cycle_sync.start_immediate_watchdog(1000);
    sink.distinct_sof=true; sink.sof_tick=500; send();
    assert(motor.accepted==0 && motor.target==0);
    assert(!foc_cycle_sync.immediate_watchdog_expired(1499,false));
    assert(foc_cycle_sync.immediate_watchdog_expired(1500,false));

    // The frame predates the current Enable even though it is <50 ms old.
    reset(); sink.distinct_sof=true; sink.sof_tick=998; send();
    assert(motor.accepted==0);
    assert(foc_cycle_sync.immediate_watchdog_expired(1499,false));
    reset(); foc_cycle_sync.reset_session(); send();
    assert(motor.accepted==1 && "A fresh CAN command after Serial must still be able to arm the deadline");
    assert(foc_cycle_sync.immediate_watchdog_expired(1500,false));

    for(unsigned fault=0;fault<11;++fault) {
        reset();
        uint8_t sender=42; float value=.25f;
        switch(fault) {
            case 0: sender=97; break;
            case 1: sink.known=false; break;
            case 2: timer.SR=TIM_SR_UIF; break;
            case 3: sink.tick=500; break;
            case 4: sink.tick=1001; break;
            case 5: motor.on=false; break;
            case 6: motor.valid=false; break;
            case 7: manager.running=false; break;
            case 8: value=NAN; break;
            case 9: timer.CNT=sink.tick=1499; break;
            case 10: sink.distinct_sof=true; sink.sof_tick=999; break;
        }
        send(sender,value);
        assert(motor.accepted==0 && "Rejected input must not change the target");
        assert(foc_cycle_sync.immediate_watchdog_expired(1501,false) &&
               "Rejected input must not refresh the old deadline");
    }
    reset(); foc_cycle_sync.set_mode(SyncMode::Synchronized); send();
    assert(motor.accepted==0);
    for(size_t n=0;n<9;++n) {
        if(n==6 || n==7) continue;
        reset(); uint8_t data[9]{3};
        CanardRxTransfer transfer{}; transfer.metadata.remote_node_id=42;
        transfer.payload=data; transfer.payload_size=n; servo.accept(&transfer);
        assert(motor.accepted==0);
    }
    reset(); uint8_t missing_index[6]{3,0,0,0,0,1};
    CanardRxTransfer transfer{}; transfer.metadata.remote_node_id=42;
    transfer.payload=missing_index; transfer.payload_size=sizeof(missing_index);
    servo.accept(&transfer); assert(motor.accepted==0);
    for(uint8_t count : {0,2,255}) {
        reset(); uint8_t data[7]{3,0,0,0,0,count,17};
        transfer.payload=data; transfer.payload_size=sizeof(data);
        servo.accept(&transfer); assert(motor.accepted==0);
    }
    puts("PASS: production Servo accepts only fresh valid master commands; timeout survives receipt and invalid inputs cannot renew it.");
}
'''
with tempfile.TemporaryDirectory(prefix="vbdrive-servo-guard-") as directory:
    tmp = Path(directory)
    (tmp / "test.cpp").write_text(source)
    subprocess.run([
        "g++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
        "-I" + str(root / "App"),
        "-I" + str(root / "Drivers/libcxxcanard/libs"),
        "-I" + str(root / "build/Release/cyphal_types/c"),
        str(tmp / "test.cpp"), str(root / "App/foc_cycle_sync.cpp"),
        "-o", str(tmp / "test"),
    ], check=True)
    subprocess.run([str(tmp / "test")], check=True)
