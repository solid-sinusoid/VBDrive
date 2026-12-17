#pragma once
#include <voltbro/motors/bldc/vbdrive/ncv_pwl.hpp>
#include <cstring>

// Keep the previous transfer function in the unused page after the rotor record.
constexpr unsigned previous_pwl = 0x2140;
static_assert(CALIBRATION_PLACEMENT+sizeof(CalibrationData)<=previous_pwl);
static_assert(previous_pwl+sizeof(ncv::Table)<=IND_SENSOR_STATE_PLACEMENT);
static_assert(CONFIG_PLACEMENT+sizeof(DriveConfig)<=previous_pwl ||
              CONFIG_PLACEMENT>=previous_pwl+sizeof(ncv::Table));
static_assert(offsetof(CalibrationData,was_calibrated)==0);

template<class Storage>
bool calibration_ready(Storage& store, bool ready) {
    uint8_t flag=ready, check=0xff;
    return !store.write(&flag,CALIBRATION_PLACEMENT) &&
           !store.read(&check,CALIBRATION_PLACEMENT) && check==flag;
}

template<class Storage>
bool begin_output_calibration(Storage& store, ncv::Table& prior) {
    ncv::Table check;
    return !store.write(&prior,previous_pwl) && !store.read(&check,previous_pwl) &&
           !std::memcmp(&check,&prior,sizeof(prior)) && calibration_ready(store,false);
}

template<class Storage>
bool save_rotor(Storage& store, CalibrationData& data) {
    if (data.was_calibrated || store.write(&data,CALIBRATION_PLACEMENT)) return false;
    auto* bytes=reinterpret_cast<const uint8_t*>(&data);
    for (unsigned i=0; i<sizeof(data); i+=64) {
        uint8_t page[64];
        unsigned remaining=sizeof(data)-i;
        if (store.read(&page,CALIBRATION_PLACEMENT+i) ||
            std::memcmp(page,bytes+i,remaining<64 ? remaining : 64)) return false;
    }
    return true;
}
