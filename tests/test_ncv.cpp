#include "../Drivers/libvoltbro/voltbro/motors/bldc/vbdrive/ncv_snapshot.hpp"
#include "../App/ncv_service_probe.hpp"
#include <cassert>
#include <initializer_list>
#include <cmath>
#include "../Drivers/libvoltbro/voltbro/motors/bldc/vbdrive/ncv_pwl.hpp"

static void check_sweep(int gear, int direction) {
    ncv::Sweep sweep{};
    ncv::Table prior{}, result{};
    prior.identity();
    for (int pass=0; pass<2; ++pass) {
        sweep = {};
        for (int leg=0; leg<2; ++leg) {
            for (int i=0; i<=3700; ++i) {
                double raw = 312. + direction * (leg ? 3700-i : i)*.1;
                double actual = raw + 5*std::sin(raw*3.14159265/180);
                auto code = uint16_t(std::lround(raw*65536/360));
                assert(sweep.add(leg, prior.input(prior.output(code)),
                      uint16_t(std::lround(actual*gear*65536/360)),gear));
                if (i==1800) assert(!sweep.complete(leg));
            }
            assert(sweep.complete(leg));
        }
        assert(sweep.fit(result));
        assert(result.valid());
        assert(std::abs(int(result.output(16384))-17294)<50);
        assert(std::abs(int(result.output(49152))-48242)<50);
        prior=result;
    }
    sweep={};
    assert(sweep.add(0,0,0,gear));
    assert(!sweep.add(0,1,30000,gear));
    assert(!sweep.fit(result));
}

static void check_residual() {
    ncv::Sweep sweep{};
    ncv::Residual correction{};
    assert(!sweep.fit_residual(correction));
    for (int leg=0; leg<2; ++leg) {
        sweep.travel[leg]=leg ? -65536 : 65536;
        for (int i=0; i<360; ++i) {
            int n=leg ? 3 : 1;
            sweep.count[leg][i]=n;
            sweep.sum[leg][i]=n*(700+(leg ? 10 : -10)+(i==359 ? 72 : i==90 ? -36 : 0));
        }
    }
    assert(sweep.fit_residual(correction));
    // Bin 359 contributes 5/36 at zero and 1/36 at 354 degrees.
    assert(correction.q[0]==0 && correction.q[59]==-8*128);
    assert(correction.q[15]==-16*128 && correction.q[1]==-10*128);
    assert(correction.apply(0)==0 && correction.apply(65535)==65535);
    assert(std::abs(correction.apply(16384)-16368)<.01f);
    for (int i=1;i<=65535;++i)
        assert(correction.apply(i)>correction.apply(i-1));
    sweep.sum[0][90]-=200;
    assert(!sweep.fit_residual(correction));
}

int main() {
    check_residual();
    uint32_t runtime[6]{};
    unsigned request=0;
    ncv::read_runtime(runtime,[&](uint32_t tx) {
        constexpr unsigned addresses[]={0,8,1,4,5,10,0};
        assert(tx==ncv::frame(addresses[request]<<2));
        return request++;
    });
    for(unsigned i=0;i<6;++i) assert(runtime[i]==i+1);
    uint16_t sample[16]{};
    ncv::pack_passive(sample,0x76543210,1234,false,[](uint32_t) {
        static unsigned counter=0;
        return 0x80000000u + counter++ * 0x10001u;
    });
    assert(sample[0]==0x3210 && sample[1]==0x7654 && sample[2]==1234 && !sample[3]);
    for(unsigned i=0;i<6;++i) {
        assert(sample[4+2*i]==0x8001+i && sample[5+2*i]==i+1);
    }
    for (int gear : {10,36}) for(int sign : {-1,1}) check_sweep(gear,sign);
    static_assert(ncv::crc_cal == 0xfea6 && ncv::crc_pos1 == 0x2daf);
    uint32_t replies[21]{};
    unsigned sent = 0;
    ncv::probe(replies, [&](uint32_t tx) {
        if (sent == 0) assert(tx == 0xfb3e);
        else if (sent == 20) assert(tx == 0x381);
        else {
            assert(((tx >> 7) & 7) == 4); // READ only, never WRITE or PROG
            assert((tx >> 10) == sent + 6 && (tx & 127) == 1);
        }
        return ++sent;
    });
    assert(sent == 21 && replies[0] == 1 && replies[20] == 21);
    // Known operational commands from VBDrive, including the service key (never sent).
    assert(ncv::frame(0) == 0xd1);
    assert(ncv::frame(0xfb) == 0xfb3e);
    assert(ncv::frame(0x35) == 0x355a);
    assert(ncv::frame(0x0a02fe) == 0x0a02fe88); // NCV77320 datasheet example.
    // J3: POS_ERR set on RT8 and EEPROM responses only; SPI_ERR stays clear.
    constexpr uint32_t wire[] = {
        0x21f60093, 0x21f610e3, 0x80002426, 0x0b323565, 0x00044559, 0x557d, 0x65ed,
        0x759d, 0x7400858f, 0x9533, 0xffffa55f, 0xffffb52f, 0xc584, 0xd5f4, 0xe564,
        0xf514, 0x5ca, 0x20dc15bf, 0x252a, 0x355a, 0x450d, 0x557d, 0x65ed, 0x759d,
        0x8543, 0x9533, 0x20dca5a6, 0xb5d3, 0xc584, 0xd5f4, 0xe564, 0xf514, 0x5ca,
        0x15ba, 0x252a, 0x0b323565, 0x450d, 0x557d, 0x65ed, 0x759d, 0x21f48030, 0x21f49040
    };
    static_assert(sizeof(wire) / sizeof(*wire) == ncv::Snapshot::count);
    ncv::Snapshot replay;
    unsigned index = 0;
    assert(replay.read([&](uint32_t) { return wire[index++]; }));
    assert(replay.error == 0 && replay.replies[2] >> 16 == 0x8000);
    for (unsigned bad : {2u, 41u}) {
        ncv::Snapshot fault;
        index = 0;
        bool restored = fault.read([&](uint32_t) {
            unsigned i = index++;
            if (i != bad) return wire[i];
            return ncv::frame((wire[i] >> 8) | (bad == 2 ? 8 : 4));
        });
        assert(fault.error == bad && restored == (bad == 2));
    }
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
