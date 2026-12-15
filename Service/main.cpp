#include "eeprom.hpp"
#include "i2c.h"
#ifdef EEPROM_REPAIR
#include "service-reference.hpp"
#endif

extern "C" {
void service_init();
extern FDCAN_HandleTypeDef hfdcan1;
}

struct Device {
    uint8_t uid[12];
    static constexpr uint16_t address = 0x50 << 1;
    uint32_t millis() { return HAL_GetTick(); }
    bool read(uint16_t offset, uint8_t* out, uint16_t n) {
        return HAL_I2C_Mem_Read(&hi2c2, address, offset, I2C_MEMADD_SIZE_16BIT, out, n, 100) == HAL_OK;
    }

#ifdef EEPROM_REPAIR
    bool restore_byte() {
        uint8_t value = 0x67;
        if (HAL_I2C_Mem_Write(&hi2c2, address, 0, I2C_MEMADD_SIZE_16BIT, &value, 1, 100) != HAL_OK)
            return false;
        HAL_Delay(10);
        return HAL_I2C_IsDeviceReady(&hi2c2, address, 2, 20) == HAL_OK;
    }

    uint64_t random_token() {
        __HAL_RCC_HSI48_ENABLE();
        const auto start = millis();
        while (!(RCC->CRRCR & RCC_CRRCR_HSI48RDY))
            if (millis() - start >= 10) return 0;
        __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
        __HAL_RCC_RNG_CLK_ENABLE();
        RNG->CR = RNG_CR_RNGEN;
        uint64_t token = 0;
        for (int i = 0; i < 2; ++i) {
            while (!(RNG->SR & RNG_SR_DRDY))
                if (millis() - start >= 20) return 0;
            if (RNG->SR & (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)) return 0;
            token = (token << 32) | RNG->DR;
        }
        return token;
    }
#endif
};

int main() {
    service_init();
    Device io{};
    memcpy(io.uid, reinterpret_cast<const void*>(UID_BASE), sizeof io.uid);
#ifdef EEPROM_REPAIR
    eeprom::Service<Device, true, approval> service{io, reference};
#else
    eeprom::Service<Device, false> service{io};
#endif
    FDCAN_TxHeaderTypeDef tx{};
    tx.Identifier = 0x18ff5102;
    tx.IdType = FDCAN_EXTENDED_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_64;
    tx.BitRateSwitch = FDCAN_BRS_ON;
    tx.FDFormat = FDCAN_FD_CAN;
    for (;;) {
        service.expire();
        if (!HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0)) continue;
        FDCAN_RxHeaderTypeDef rx{};
        uint8_t frame[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx, frame) != HAL_OK ||
            rx.IdType != FDCAN_EXTENDED_ID || rx.Identifier != 0x18ff5101 ||
            rx.RxFrameType != FDCAN_DATA_FRAME || rx.FDFormat != FDCAN_FD_CAN ||
            rx.BitRateSwitch != FDCAN_BRS_ON || rx.DataLength != FDCAN_DLC_BYTES_32) continue;
        eeprom::Request q;
        memcpy(&q, frame, sizeof q);
        eeprom::Response response;
        if (!service.handle(q, response)) continue;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, reinterpret_cast<uint8_t*>(&response)) != HAL_OK)
            continue;
        if (q.op == eeprom::Reset && response.header.status == eeprom::Ok) {
            const auto start = HAL_GetTick();
            while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) != 3 && HAL_GetTick() - start < 50) {}
            NVIC_SystemReset();
        }
    }
}
