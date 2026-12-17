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

// Two spare pages between the PWL backup and sensor state. The rotor header
// selects the format, so legacy records never pick up an unrelated table.
constexpr uint32_t residual_type_id=0x89ABCD0F;
constexpr unsigned residual_address=0x2180;
struct ResidualRecord {
    ncv::Residual table;
    uint16_t crc;
    uint16_t checksum() const {
        return ncv::memory_crc(reinterpret_cast<const uint16_t*>(table.q),table.knots);
    }
};
static_assert(sizeof(ResidualRecord)==122);
static_assert(previous_pwl+sizeof(ncv::Table)<=residual_address);
static_assert(residual_address+sizeof(ResidualRecord)<=IND_SENSOR_STATE_PLACEMENT);
static_assert(CONFIG_PLACEMENT+sizeof(DriveConfig)<=residual_address ||
              CONFIG_PLACEMENT>=residual_address+sizeof(ResidualRecord));

template<class Storage>
bool load_residual(Storage& store, const CalibrationData& data, ncv::Residual& out) {
    // An erased or torn EEPROM byte is not a valid C++ bool.
    if (*reinterpret_cast<const unsigned char*>(&data.was_calibrated)!=1) return false;
    if (data.type_id==CalibrationData::TYPE_ID) {
        out={};
        return true;
    }
    ResidualRecord record;
    if (data.type_id!=residual_type_id || store.read(&record,residual_address) ||
        record.crc!=record.checksum() || record.table.q[0]) return false;
    for (int q:record.table.q) if (std::abs(q)>182*ncv::Residual::scale) return false;
    out=record.table;
    return true;
}

template<class Storage>
bool save_residual(Storage& store, const ncv::Residual& table) {
    ResidualRecord record{table,0}, check;
    record.crc=record.checksum();
    return !store.write(&record,residual_address) && !store.read(&check,residual_address) &&
           !std::memcmp(&check,&record,sizeof(record));
}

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
    data.type_id=residual_type_id;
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
