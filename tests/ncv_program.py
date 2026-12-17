"""Exercise the actual sensor startup with an SPI/EEPROM double, including lost writes."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
folder = root / 'Drivers/libvoltbro/voltbro/motors/bldc/vbdrive'
source = (folder / 'vbdrive.hpp').read_text()
body = source[source.index('class InductiveSensor:'):source.index('enum class AngleEncoderType')]
code = r'''
#include <cassert>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include "ncv_pwl.hpp"
#define HAL_OK 0
#define HAL_IMPORTANT(x) assert((x)==0);
#define FORCE_INLINE inline
using encoder_data = uint16_t;
constexpr float TWO_PI=6.2831853f, PI_F=TWO_PI/2;
struct SPI_HandleTypeDef {};
struct EEPROM {
    bool saved=false;
    template<class T> int read(T* s,int){s->reset();s->was_programmed=saved;return 0;}
    template<class T> int write(T* s,int){saved=s->was_programmed;return 0;}
};
struct Fake {
    uint16_t mem[64]{},ram[64]{};
    int lost=-1, programs=0, flags=0, writes=0, position=123;
    unsigned counter=0, last=0, hi=0, status=0, corrupt=0;
    bool service=false, lower=false, empty_first=false;
    void reset() {
        std::copy_n(mem,64,ram);
        service=false; lower=false; last=counter=0;
    }
    unsigned reply() {
        if(empty_first && !counter) return 0;
        if(service && last) {
            if(lost==77) return 0x21f5bb84; // J3 declined entry after operational traffic.
            return (unsigned(ram[last])<<16) | ((counter&15)<<12) | 0x401 | (last<<1);
        }
        bool bad = ram[7]!=0xfea6;
        for(int i:{12,21,30,39}) bad |= ram[i]!=ncv::memory_crc(ram+i+1,i==39?4:8);
        unsigned value = last&1 ? ram[last>>2] : last==32 ? flags | (bad ? 0x8000 : 0) : position;
        return ncv::frame((value<<8)|((counter&15)<<4)|(last&3)|status)^corrupt;
    }
    void send(unsigned word) {
        if(empty_first && !counter){empty_first=false;return;}
        if (!service) {
            if (word==0xfb3e) {assert(counter==0);service=true;++counter;return;}
            assert(ncv::frame(word>>8)==word);
            last=word>>8; ++counter; return;
        }
        int addr=(word>>10)&63, end=(word>>1)&63;
        switch ((word>>7)&7) {
            case 4: last=addr;++counter;break;
            case 2: ram[addr]=word>>16; break;
            case 6:
                ++programs;
                for(int i=addr;i<=end;++i) {
                    if(i!=lost) mem[i]=ram[i];
                    ++writes;
                }
                break;
            case 7: service=false;break;
            default: assert(false);
        }
    }
} chip;
bool selected=false;
struct GpioPin {void reset(){selected=true;chip.lower=false;} void set(){selected=false;}};
struct SPIMixin {
    SPI_HandleTypeDef* spi=nullptr;
    SPIMixin(SPI_HandleTypeDef*,void(*)()){}
    bool spi_healthy() const {return true;}
    uint16_t pending=0;
    bool spi_begin_command(uint16_t tx){return spi_transmit_command_receive(tx,pending);}
    bool spi_receive_response(uint16_t& rx){rx=pending;return true;}
    bool spi_transmit_command_receive(uint16_t tx,uint16_t& rx) {
        if(!chip.lower){chip.hi=tx;rx=chip.reply()>>16;chip.lower=true;}
        else {rx=chip.reply();chip.send((chip.hi<<16)|tx);}
        return true;
    }
};
#define LL_GPIO_SetOutputPin(...) chip.reset()
#define LL_GPIO_ResetOutputPin(...) assert(!selected)
#define LL_SPI_Enable(...) ((void)0)
void HAL_Delay(unsigned){}
BODY
#include "ncv_j3_repair.hpp"
struct Repair : J3Repair {
    using J3Repair::J3Repair;
    bool run(ncv::Snapshot& data, bool wrong=false, bool pwm=false) {
        const uint32_t uid[]={wrong ? 0u : 0x0040001eu, 0x36305006, 0x20363355};
        return snapshot(data) && repair(data,uid,pwm);
    }
};
int main(){
    EEPROM storage;
    InductiveSensor shaft(storage,0,nullptr,{});
    auto sample = [&](int code) {
        chip.position=uint16_t(code);
        auto old=shaft.get_raw_value();
        for(int i=0;i<9;++i)shaft.update(true);
        assert(selected && shaft.get_raw_value()==old);
        shaft.update(true);
        assert(shaft.get_raw_value()==chip.position);
        float angle=shaft.get_angle();
        for(int i=0;i<8;++i)shaft.update(true);
        assert(!selected);
        assert(shaft.get_angle()==angle);
        return (angle/TWO_PI+shaft.get_revolutions())*65535.f;
    };
    assert(std::abs(sample(64000)-64000)<.01f);
    for (int i=0;i<200;++i)
        assert(std::abs(sample(64000+(i%2 ? 5 : -5))-64000)<2.f);
    for(int dir:{1,-1}) {
        for(int i=1;i<=200;++i) {
            int q=(dir==1 ? 64000 : 66000)+dir*i*10;
            assert(std::abs(sample(q)-q)<(i<80 ? 40.f : 2.f));
        }
    }
    assert(std::abs(sample(60000)-60000)<.01f);
    assert(std::abs(sample(60000)-60000)<.01f);
    sample(60005);
    chip.position=60010;
    for(int i=0;i<10;++i)shaft.update(false);
    assert(std::abs(shaft.get_angle()/TWO_PI*65535.f-60010)<.01f);
    for(int i=0;i<8;++i)shaft.update(false);
    assert(std::abs(sample(60010)-60010)<.01f);
    shaft.residual.q[30]=16*128;
    assert(std::abs(sample(32768)-32784)<.02f);
    assert(std::abs(sample(32768)-32784)<.02f);
    chip.position=32768;
    for(int i=0;i<10;++i)shaft.update(false);
    assert(shaft.get_raw_value()==32768 && std::abs(shaft.get_angle()/TWO_PI*65535.f-32784)<.02f);
    for(int i=0;i<8;++i)shaft.update(false);
    for(int lost: {-1,7,8,12,13,15,99}){
        chip=Fake{};
        chip.lost=lost;
        chip.flags=lost==99 ? 0x8000 : 0;
        chip.mem[7]=2866;chip.mem[12]=29696;chip.mem[13]=3296;
        chip.mem[14]=65535;chip.mem[15]=62240;
        chip.mem[21]=chip.mem[30]=8412;chip.mem[39]=2866;
        EEPROM e;
        InductiveSensor sensor(e,0,nullptr,{});
        bool ok=sensor.init();
        if(lost==-1){
            assert(chip.mem[7]==0xfea6 && chip.mem[12]==0x2daf);
            assert(chip.mem[8]==4 && chip.mem[13]==0 && chip.mem[14]==65535 && chip.mem[15]==65535);
            assert(ok && e.saved);
            int writes=chip.programs;
            InductiveSensor reboot(e,0,nullptr,{});
            assert(reboot.init() && chip.programs==writes);
            ncv::Table prior{}, next{}, actual{};
            for(int i=0;i<9;++i)reboot.update(); // Calibration with a pending SPI read.
            assert(selected);
            assert(reboot.read_table(prior) && prior.output(12345)==12345);
            for(int i=0;i<9;++i)reboot.update();
            assert(selected); // Polling resumes with a new frame.
            for(int i=0;i<9;++i)reboot.update();
            assert(!selected);
            chip.empty_first=true;
            assert(reboot.read_table(prior));
            uint16_t pos;
            uint32_t frames[2]{};
            reboot.residual.q[1]=100*128; // Recalibration must still see the native NCV code.
            assert(reboot.sample_position(pos,frames)==ncv::Position::valid && pos==123);
            assert(frames[1]>>16==123 && (((frames[1]>>12)-(frames[0]>>12))&15)==1);
            chip.status=4;pos=77;
            assert(reboot.sample_position(pos,frames)==ncv::Position::unavailable && pos==77);
            chip.corrupt=1;
            assert(reboot.sample_position(pos,frames)==ncv::Position::fault && pos==77);
            chip.corrupt=0;chip.status=12;
            assert(reboot.sample_position(pos,frames)==ncv::Position::fault && pos==77);
            chip.status=0;
            next.identity();
            next.y[7]+=600;
            auto saved=chip;
            for(int drop : {12,19,21,27,30,36,39,43,77}) {
                chip=saved;
                chip.lost=drop;
                assert(!reboot.write_table(next));
            }
            chip=saved;
            assert(reboot.write_table(next));
            assert(chip.mem[13]==0 && chip.mem[28]==next.y[7] && chip.mem[43]==65535);
            assert(reboot.read_table(actual) && actual.y[7]==next.y[7]);
            int done=chip.programs;
            assert(reboot.write_table(actual) && chip.programs==done);
            next.y[1]=0;
            assert(!reboot.write_table(next) && chip.programs==done);
        }else assert(!ok && !e.saved && !sensor.healthy());
    }
    for(int fault : {0, 7, 12, 9, 22, 77, 99}){
        chip=Fake{};
        chip.mem[7]=2866;chip.mem[8]=4;chip.mem[12]=29696;
        chip.mem[14]=chip.mem[15]=65535;
        chip.mem[21]=chip.mem[30]=8412;chip.mem[39]=2866;
        if(fault==9 || fault==22) chip.mem[fault]=1;
        if(fault==99) chip.flags=1;
        chip.lost=fault;
        EEPROM e{true};
        Repair sensor(e,0,nullptr,{});
        assert(sensor.init());
        auto original=chip;
        ncv::Table prior;
        assert(!sensor.read_table(prior));
        unsigned repair=0;
        bool recognized=sensor.read_table(prior,&repair);
        assert(recognized==(fault!=9 && fault!=22 && fault!=99));
        assert(chip.writes==0);
        if(recognized){
            assert(repair==7 && prior.output(12345)==12345);
            assert(sensor.repair_crc(prior,repair)==(fault==0));
            if(fault==12){
                chip.lost=-1;
                assert(sensor.read_table(prior,&repair) && repair==12);
                assert(sensor.repair_crc(prior,repair) && chip.writes==3);
            }
            if(fault==0 || fault==12){
                assert(sensor.read_table(prior,&repair) && !repair);
                assert(sensor.read_table(prior));
            }
        }
        chip=original;
        ncv::Snapshot data;
        assert(!sensor.run(data,true) && !sensor.run(data,false,true) && chip.writes==0);
        assert(data.error==0xff01);
        assert(sensor.run(data)==(fault==0));
        assert(data.error==(fault==0 ? 0 : fault==7 ? 0xff07 : fault==12 ? 0xff0c : fault==77 ? 0xfe07 : 0xff02));
        assert(chip.writes==(fault==0 || fault==12 ? 2 : fault==7 ? 1 : 0));
        if(fault==0) {
            assert(chip.mem[7]==0xfea6 && chip.mem[12]==0x2daf);
            assert(!sensor.run(data) && chip.writes==2);
        }
    }
}
'''.replace('BODY', body)
with tempfile.TemporaryDirectory() as d:
    exe = Path(d) / 'ncv'
    subprocess.run(['c++', '-std=c++20', '-I', str(folder), '-I', str(root/'App'),
                    '-x', 'c++', '-', '-o', str(exe)], input=code, text=True, check=True)
    subprocess.run([exe], check=True, cwd=d)
