#include "app.h"
#include "i2c.h"

__attribute__((used, section(".app_manifest")))
static const BootApplicationManifest manifest = {
    .magic = APP_MANIFEST_MAGIC,
    .format_version = APP_MANIFEST_FORMAT_VERSION,
    .header_size = sizeof(BootApplicationManifest),
    .board_id = APP_MANIFEST_BOARD_ID,
    .config_abi = VBDRIVE_CONFIG_TYPE_ID,
    .boot_protocol = APP_BOOT_PROTOCOL_VERSION,
    .app_start = APP_START_ADDR,
    .app_end = APP_END_ADDR,
};

void SysTick_Handler(void) {
    HAL_IncTick();
}

void Error_Handler(void) {
    NVIC_SystemReset();
}

void service_init(void) {
    SCB->VTOR = APP_START_ADDR;
    if (HAL_Init() != HAL_OK ||
        HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
        Error_Handler();
    RCC_OscInitTypeDef osc = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSE,
        .HSEState = RCC_HSE_BYPASS,
        .PLL = {
            .PLLState = RCC_PLL_ON, .PLLSource = RCC_PLLSOURCE_HSE,
            .PLLM = RCC_PLLM_DIV1, .PLLN = 40, .PLLP = RCC_PLLP_DIV2,
            .PLLQ = RCC_PLLQ_DIV2, .PLLR = RCC_PLLR_DIV2,
        },
    };
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
        .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK, .AHBCLKDivider = RCC_SYSCLK_DIV1,
        .APB1CLKDivider = RCC_HCLK_DIV1, .APB2CLKDivider = RCC_HCLK_DIV1,
    };
    if (HAL_RCC_OscConfig(&osc) != HAL_OK || HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_4) != HAL_OK)
        Error_Handler();

    MX_I2C2_Init();
    const BootTransportConfig transport = {0x18ff5101, 1, 1, true, true};
    configure_fdcan(&hfdcan1, &transport);
    if (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, hfdcan1.Init.DataTimeSeg1, 0) != HAL_OK ||
        HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
        Error_Handler();
}
