#!/usr/bin/env python3
"""Exercise Command 2.0 Immediate and its IRQ deadline with hardware doubles."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
interface = (root/'App/communications/cyphal/interface.hpp').read_text()
app = (root/'App/app.cpp').read_text()

def function(text, signature):
    start = text.index(signature)
    opening = text.index('{', start)
    depth, end = 1, opening+1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]

prefix = r'''
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <vector>
#include <deque>
#include <cstring>
#include <libcanard/canard.h>
#include <voltbro/foc/command_2_0.h>
#include <voltbro/foc/command_status_1_0.h>
#include "foc_cycle_sync.hpp"
#include "disable_diagnostics.hpp"
#include "fdcan_tx_policy.hpp"
#define VBDRIVE_PROFILE_RESULT(kind, accepted)
#define VBDRIVE_PROFILE_HANDLER(stats)
#define CRITICAL_SECTION(code) {code}
constexpr int HAL_OK=0;
constexpr unsigned DEFAULT_TIMEOUT_MICROS=1000000;
constexpr CanardPortID FOC_COMMAND_STATUS_PORT=3810;
uint64_t now_us=1000;
unsigned micros_calls=0;
uint64_t micros_64(){++micros_calls;return now_us;}
struct Timer;
struct Counter {
    unsigned value=0; bool wrap_on_read=false; Timer* timer=nullptr;
    Counter& operator=(unsigned v) { value=v; return *this; }
    operator unsigned();
};
struct Timer { Counter CNT{}; unsigned SR=0; } timer;
Counter::operator unsigned() {
    if (wrap_on_read) { wrap_on_read=false; value=0; timer->SR=1; }
    return value;
}
Timer* TIM2=&timer;
constexpr unsigned TIM_SR_UIF=1;
struct ImmediateTimerSnapshot { uint32_t tick; bool wrap_pending; };
using InterfacePtr=int;
template<class T> struct AbstractSubscription {
    CanardRxSubscription sub{};
    AbstractSubscription(int,CanardPortID){}
    virtual void handler(const T&,CanardRxTransfer*)=0;
    virtual void accept(CanardRxTransfer*)=0;
};
struct FOCTarget {float torque{},angle{},velocity{},angle_kp{},velocity_kp{};};
enum class VBDriveStatus{NOMINAL,COOLING_DOWN};
struct Motor {
    bool on=true,valid=true;
    VBDriveStatus status=VBDriveStatus::NOMINAL;
    FOCTarget target{};
    float kp=4,ki=1600;
    unsigned updates=0,targets=0;
    bool is_on(){return on;}
    VBDriveStatus get_status(){return status;}
    bool is_foc_point_valid(const FOCTarget& t){return valid && std::fabs(t.torque)<=5;}
    bool set_foc_point(FOCTarget t){if(!is_foc_point_valid(t))return false;target=t;++targets;return true;}
    void set_current_regulator_params(float p,float i){kp=p;ki=i;}
    void update(){++updates;}
} device;
auto get_motor(){return &device;}
struct Manager {
    bool running=true;
    bool is_app_running(){return running;}
    int set_motor_enabled(bool enabled,MotorDisableReason=MotorDisableReason::RegisterStop){device.on=enabled;if(!enabled){device.target={};reset_foc_cycle_session();}return 0;}
    static void reset_foc_cycle_session();
} manager;
auto& get_app_manager(){return manager;}
bool serial_deferred=false;
unsigned profile_main_begin(){return 0;}
void profile_main_end(unsigned){}
unsigned errors=0;
void record_invalid_command(){++errors;}
FocCycleSync foc_cycle_sync{SyncMode::Immediate};
MotorDisableDiagnostics motor_disable_diagnostics;
struct Registers {uint32_t TXBRP=0,TSCC=2;} regs;
struct Fdcan {Registers* Instance=&regs;} hfdcan1;
constexpr unsigned FDCAN_TXBRP_TRP=7;
unsigned free_slots=3,aborted=0;
unsigned HAL_FDCAN_GetTxFifoFreeLevel(Fdcan*){return free_slots;}
int HAL_FDCAN_AbortTxRequest(Fdcan*,unsigned mask){aborted=mask;free_slots=3;return 0;}
struct Sink {
    bool receipt_known=true;
    uint32_t receipt_tick=1000;
    bool received_after_tick(uint32_t& tick, bool hardware=false){
        assert(!hardware);tick=receipt_tick;return receipt_known;
    }
    std::vector<voltbro_foc_command_status_1_0> statuses;
    void send_msg(voltbro_foc_command_status_1_0* msg,unsigned port,CanardTransferID*,uint64_t,CanardPriority priority){
        assert(port==3810 && priority==CanardPriorityImmediate);
        if(msg->status==3)assert(!device.on);
        statuses.push_back(*msg);
    }
    void process_canard_tx(bool all){assert(!all);}
} sink;
auto get_interface(){return &sink;}
bool _is_cyphal_on=true;
void publish_foc_statuses();
'''
handlers = interface[interface.index('class FOCCommandSub:'):interface.index('class ServoSub:')]
helpers = function(app, 'void reset_foc_cycle_session(')
status = function(interface, 'void publish_command_status(')
status_drain = function(interface, 'void publish_foc_statuses(')
program = prefix + function(app, 'ImmediateTimerSnapshot immediate_timer_snapshot(') + status + status_drain + helpers + '\nvoid Manager::reset_foc_cycle_session(){::reset_foc_cycle_session();}\n' + handlers
program += function(app, 'extern "C" __attribute__((hot, optimize("O3"))) void main_callback(')
program += r'''
#define STM32G4 1
constexpr unsigned FDCAN_RX_FIFO0=0,FDCAN_RX_FIFO1=1;
constexpr unsigned FDCAN_TSCC_TSS=3,FDCAN_TIMESTAMP_EXTERNAL=2,TIM_CR1_CEN=1;
struct {uint32_t CNT=0,CR1=TIM_CR1_CEN;} tim3;
auto* TIM3=&tim3;
struct QueuedFrame {uint32_t id;std::vector<uint8_t> bytes;};
std::deque<QueuedFrame> hardware_fifo;
unsigned HAL_FDCAN_GetRxFifoFillLevel(void*,unsigned fifo){return fifo==0 ? hardware_fifo.size() : 0;}
struct G4CAN {
    Fdcan* handler=&hfdcan1;
    struct {uint64_t micros_64() const {return now_us;}} utilities;
    RX_FIELDS
    RX_INVALIDATE
    CanardInstance* rx=nullptr; FOCCommandSub* command=nullptr;
    unsigned delay=0;
    bool read_frame_from_fifo(CanardFrame* frame,uint8_t* bytes,unsigned) {
        const auto item=hardware_fifo.front();hardware_fifo.pop_front();
        std::memcpy(bytes,item.bytes.data(),item.bytes.size());
        *frame={item.id,item.bytes.size(),bytes};return true;
    }
    void accept_rx_frame(const CanardFrame& frame) {
        sink.receipt_known=rx_receipt_valid;sink.receipt_tick=rx_received_after_tick;
        timer.CNT=unsigned(timer.CNT)+delay;
        CanardRxTransfer transfer{};const auto accepted=canardRxAccept(rx,now_us++,&frame,0,&transfer,nullptr);
        assert(accepted>=0);
        if(accepted==1) {command->accept(&transfer);rx->memory_free(rx,transfer.payload);}
    }
    void process_canard_rx(bool all=true);
};
'''
provider_header = (root/'Drivers/libcxxcanard/cyphal/providers/G4CAN.h').read_text()
program = program.replace('RX_FIELDS',
    provider_header[provider_header.index('uint32_t rx_hardware_timestamp'):
                    provider_header.index('bool read_frame_from_fifo(')])
program = program.replace('RX_INVALIDATE',
    function(provider_header, 'void invalidate_rx_receipt(').replace(' override', ''))
program += function((root/'Drivers/libcxxcanard/cyphal/providers/G4CAN.cpp').read_text(),'void G4CAN::process_canard_rx(')
program += r'''
void test_fifo_to_irq(FOCCommandSub& command) {
  for(size_t mtu : {8,64}) {
    foc_cycle_sync.set_mode(SyncMode::Immediate);device=Motor{};timer.SR=0;timer.CNT=900;
    auto alloc=+[](CanardInstance*,size_t n){return std::malloc(n);};
    auto release=+[](CanardInstance*,void* p){std::free(p);};
    auto tx=canardInit(alloc,release),rx=canardInit(alloc,release);tx.node_id=42;rx.node_id=1;
    auto queue=canardTxInit(32,mtu);CanardRxSubscription subscription{};
    assert(canardRxSubscribe(&rx,CanardTransferKindMessage,2301,30,0,&subscription)>=0);
    G4CAN g;g.rx=&rx;g.command=&command;g.process_canard_rx();
    auto send=[&](uint16_t cycle) {
      voltbro_foc_command_2_0 cmd{};cmd.cycle_id=cycle;cmd._torque.newton_meter=1;
      uint8_t bytes[30];size_t size=30;assert(voltbro_foc_command_2_0_serialize_(&cmd,bytes,&size)==0);
      CanardTransferMetadata meta{CanardPriorityImmediate,CanardTransferKindMessage,2301,CANARD_NODE_ID_UNSET,CanardTransferID(cycle&31)};
      assert(canardTxPush(&queue,&tx,now_us+1000000,&meta,size,bytes)>0);
      while(auto* item=canardTxPeek(&queue)) {
        const auto* data=static_cast<const uint8_t*>(item->frame.payload);
        hardware_fifo.push_back({item->frame.extended_can_id,{data,data+item->frame.payload_size}});
        release(&tx,canardTxPop(&queue,item));
      }
      while(!hardware_fifo.empty()) g.process_canard_rx();
      main_callback();
    };
    timer.CNT=1000;foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    timer.CNT=1100;send(1);assert(device.targets==0); // FIFO bound predates On.
    g.process_canard_rx();timer.CNT=1200;send(2);
    assert(device.targets==(mtu==64 ? 1 : 0)); // Fragments cannot refresh the deadline.
    timer.CNT=1499;main_callback();assert(device.on);
    timer.CNT=mtu==64 ? 1600 : 1500;main_callback();assert(!device.on);
    g.process_canard_rx();timer.CNT=1700;send(3);assert(!device.on);
    device.on=true;timer.CNT=2000;foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    timer.CNT=2001;g.process_canard_rx();g.delay=500;
    const auto targets=device.targets;send(4);assert(!device.on && device.targets==targets);
    canardRxUnsubscribe(&rx,CanardTransferKindMessage,2301);
  }
}
'''
program += r'''
void stage(FOCCommandSub& sub,uint16_t cycle,uint8_t source=42){
    voltbro_foc_command_2_0 cmd{};cmd.cycle_id=cycle;
    cmd._torque.newton_meter=1;cmd.angle.radian=.5f;
    cmd.I_kp.value=3;cmd.I_ki.value=400;
    CanardRxTransfer transfer{};transfer.timestamp_usec=now_us;transfer.metadata.remote_node_id=source;
    sub.handler(cmd,&transfer);
}
int main(){
    timer.CNT.timer=&timer;
    FOCCommandSub command(0,2301);
    auto enable=[] {
        device.on=true;manager.running=true;device.valid=true;device.status=VBDriveStatus::NOMINAL;
        timer.CNT=1000;foc_cycle_sync.start_immediate_watchdog(1000);
        timer.CNT=sink.receipt_tick=1001;
    };
    enable();main_callback();assert(device.targets==0 && micros_calls==0);
    const auto before=sink.statuses.size();
    stage(command,1,43);main_callback();
    assert(device.targets==0 && sink.statuses.size()==before && micros_calls==0);
    // DSDL implicit zero-extension must not turn a truncated/old command into a new target.
    uint8_t wire[30]{};voltbro_foc_command_2_0 msg{};msg.cycle_id=30;
    size_t size=sizeof(wire);assert(voltbro_foc_command_2_0_serialize_(&msg,wire,&size)==0);
    CanardRxTransfer short_transfer{};short_transfer.payload=wire;short_transfer.payload_size=20;
    short_transfer.metadata.remote_node_id=42;short_transfer.timestamp_usec=now_us;
    command.accept(&short_transfer);
    assert(sink.statuses.size()==before && !foc_cycle_sync.consume_armed(now_us));
    regs.TXBRP=7;free_slots=0;stage(command,1);
    assert(!device.targets && device.kp==4 && aborted==7);
    main_callback();assert(device.targets==1 && device.target.torque==1 && device.target.angle==.5f);
    assert(device.kp==3 && device.ki==400 && micros_calls==1);
    main_callback();assert(device.targets==1 && micros_calls==1);
    // OFF, maintenance and thermal fault cannot retain a command for later replay.
    for(unsigned reason=0;reason<3;++reason){
        enable();stage(command,3);
        if(reason==0)device.on=false;
        if(reason==1)manager.running=false;
        if(reason==2)device.status=VBDriveStatus::COOLING_DOWN;
        main_callback();
        device.on=true;manager.running=true;device.status=VBDriveStatus::NOMINAL;
        main_callback();assert(device.targets==1);
    }
    // Invalidated limits at apply time fail closed and report rejection instead of APPLIED.
    enable();stage(command,4);device.valid=false;
    main_callback();assert(!device.on && device.targets==1);
    // Immediate timeout is checked in the real IRQ adapter even if thread mode stalls.
    foc_cycle_sync.set_mode(SyncMode::Immediate);device=Motor{};timer.CNT=UINT32_MAX-99U;
    foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    timer.CNT=399;main_callback();assert(device.on);
    timer.CNT=400;main_callback();assert(!device.on);
    const auto targets_after_timeout=device.targets;
    stage(command,8);main_callback();assert(!device.on && device.targets==targets_after_timeout);
    device.on=true;timer.CNT=1000;foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    timer.CNT=1001;sink.receipt_tick=1001;
    stage(command,9);main_callback();assert(device.on && device.targets==targets_after_timeout+1);
    timer.CNT=1500;main_callback();assert(device.on);
    timer.CNT=1501;main_callback();assert(!device.on);
    device.on=true;timer.CNT=1000;foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    timer.SR=TIM_SR_UIF;main_callback();assert(!device.on);
    timer.SR=0;
    device.on=true;timer.CNT=UINT32_MAX-1U;foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    timer.CNT.wrap_on_read=true;main_callback();assert(device.on);
    timer.CNT=1;main_callback();assert(device.on);
    timer.SR=0;
    device.on=true;timer.CNT=2000;foc_cycle_sync.start_immediate_watchdog(timer.CNT);
    auto before_rx_targets=device.targets;
    sink.receipt_known=false;stage(command,10);main_callback();
    assert(device.targets==before_rx_targets);
    sink.receipt_known=true;sink.receipt_tick=1499;
    stage(command,11);main_callback();assert(device.targets==before_rx_targets);
    sink.receipt_tick=2001;timer.CNT=2100;
    stage(command,12);main_callback();assert(device.targets==before_rx_targets+1);
    timer.CNT=2500;main_callback();assert(device.on);
    timer.CNT=2501;main_callback();assert(!device.on);
    test_fifo_to_irq(command);
    // Characterize the overlap: two meaningful old fields can occupy exactly
    // the bytes seen as a new 30-byte command after CAN FD padding/extent truncation.
    // A source/size check alone is not a safe version discriminator.
    auto alloc=+[](CanardInstance*,size_t n){return std::malloc(n);};
    auto release=+[](CanardInstance*,void* p){std::free(p);};
    auto tx=canardInit(alloc,release),rx=canardInit(alloc,release);
    tx.node_id=42;rx.node_id=1;
    auto queue=canardTxInit(8,64);CanardRxSubscription subscription{};
    assert(canardRxSubscribe(&rx,CanardTransferKindMessage,2108,30,0,&subscription)>=0);
    uint8_t legacy[28]{};legacy[0]=1;
    CanardTransferMetadata metadata{CanardPriorityImmediate,CanardTransferKindMessage,2108,CANARD_NODE_ID_UNSET,0};
    assert(canardTxPush(&queue,&tx,now_us+1000000,&metadata,sizeof(legacy),legacy)>0);
    auto* item=canardTxPeek(&queue);CanardRxTransfer transfer{};
    assert(canardRxAccept(&rx,now_us,&item->frame,0,&transfer,nullptr)==1);
    assert(transfer.payload_size==30); // 28-byte legacy data is indistinguishable by length.
    release(&rx,transfer.payload);release(&tx,canardTxPop(&queue,item));
    canardRxUnsubscribe(&rx,CanardTransferKindMessage,2108);
}
'''
with tempfile.TemporaryDirectory(prefix='vbdrive-sync-app-') as directory:
    path = Path(directory)
    (path/'test.cpp').write_text(program)
    lib = root/'Drivers/libcxxcanard/libs/libcanard'
    subprocess.run(['cc','-std=c11','-I'+str(lib),'-c',str(lib/'canard.c'),
                    '-o',str(path/'canard.o')],check=True)
    subprocess.run(['c++','-std=c++20','-Wall','-Wextra','-Werror',
                    '-I'+str(root/'App'),'-I'+str(root/'Drivers/libcxxcanard/libs'),
                    '-I'+str(root/'build/Release/cyphal_types/c'),str(path/'test.cpp'),
                    str(root/'App/foc_cycle_sync.cpp'),str(path/'canard.o'),'-o',str(path/'test')],check=True)
    subprocess.run([str(path/'test')],check=True)
print('PASS: Command 2.0 Immediate, idle IRQ skips timestamp, master gate, OFF, faults and watchdog')
