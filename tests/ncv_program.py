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
#include "ncv_snapshot.hpp"
#define HAL_OK 0
#define HAL_IMPORTANT(x) assert((x)==0);
#define FORCE_INLINE inline
using encoder_data = uint16_t;
constexpr float TWO_PI=6.2831853f, PI_F=TWO_PI/2;
struct SPI_HandleTypeDef {};
struct LowPassFilter { LowPassFilter(float){} };
struct EEPROM {
    bool saved=false;
    template<class T> int read(T* s,int){s->reset();s->was_programmed=saved;return 0;}
    template<class T> int write(T* s,int){saved=s->was_programmed;return 0;}
};
struct Fake {
    uint16_t mem[64]{},ram[64]{};
    int lost=-1, programs=0, flags=0;
    unsigned counter=0, last=0, hi=0;
    bool service=false, lower=false;
    void reset() {
        std::copy_n(mem,64,ram);
        service=false; lower=false; last=counter=0;
    }
    unsigned reply() {
        unsigned value = last&1 ? ram[last>>2] : last==32 ? flags : 123;
        return ncv::frame((value<<8)|((counter&15)<<4)|(last&3));
    }
    void send(unsigned word) {
        if (!service) {
            if (word==0xfb3e) {service=true;return;}
            assert(ncv::frame(word>>8)==word);
            last=word>>8; ++counter; return;
        }
        int addr=(word>>10)&63, end=(word>>1)&63;
        switch ((word>>7)&7) {
            case 2: ram[addr]=word>>16; break;
            case 6:
                ++programs;
                for(int i=addr;i<=end;++i) if(i!=lost) mem[i]=ram[i];
                break;
            case 7: service=false;break;
            default: assert(false);
        }
    }
} chip;
struct GpioPin {void reset(){chip.lower=false;} void set(){}};
struct SPIMixin {
    SPI_HandleTypeDef* spi=nullptr;
    SPIMixin(SPI_HandleTypeDef*,void(*)()){}
    bool spi_healthy() const {return true;}
    bool spi_transmit_command_receive(uint16_t tx,uint16_t& rx) {
        if(!chip.lower){chip.hi=tx;rx=chip.reply()>>16;chip.lower=true;}
        else {rx=chip.reply();chip.send((chip.hi<<16)|tx);}
        return true;
    }
};
#define LL_GPIO_SetOutputPin(...) chip.reset()
#define LL_GPIO_ResetOutputPin(...) ((void)0)
#define LL_SPI_Enable(...) ((void)0)
void HAL_Delay(unsigned){}
BODY
int main(){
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
        }else assert(!ok && !e.saved && !sensor.healthy());
    }
}
'''.replace('BODY', body)
with tempfile.TemporaryDirectory() as d:
    exe = Path(d) / 'ncv'
    subprocess.run(['c++', '-std=c++20', '-I', str(folder), '-I', str(root/'App'),
                    '-x', 'c++', '-', '-o', str(exe)], input=code, text=True, check=True)
    subprocess.run([exe], check=True, cwd=d)
