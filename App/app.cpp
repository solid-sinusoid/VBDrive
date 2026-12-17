#define NANOPRINTF_IMPLEMENTATION
#define NANOPRINTF_USE_FIELD_WIDTH_FORMAT_SPECIFIERS 1
#define NANOPRINTF_USE_PRECISION_FORMAT_SPECIFIERS   1
#define NANOPRINTF_USE_FLOAT_FORMAT_SPECIFIERS       1 // float
#define NANOPRINTF_USE_LARGE_FORMAT_SPECIFIERS       1 // 'l' (long), 'll' (long long)
#define NANOPRINTF_USE_SMALL_FORMAT_SPECIFIERS       1 // 'hh' (char), 'h' (short)
#define NANOPRINTF_USE_BINARY_FORMAT_SPECIFIERS      0 // %b (binary)
#define NANOPRINTF_USE_WRITEBACK_FORMAT_SPECIFIERS   0 // %n
#include "nanoprintf.h"

#include "app.h"
#include "config/config.hpp"
#include "state_manager/state_manager.h"
#include "profiling.hpp"
#include "monotonic_micros.hpp"
#include "communications/serial/setup.hpp"
#include "communications/cyphal/setup.hpp"
#include "communications/cyphal/interface.hpp"
#include <memory>
#include <type_traits>
#include "tim.h"
#include "i2c.h"
#include "adc.h"
#include "spi.h"
#include "cordic.h"
#include <voltbro/devices/stspin32g4.hpp>
#include <voltbro/eeprom/eeprom.hpp>
#include <voltbro/encoders/ASxxxx/AS5047P.hpp>
#include <voltbro/motors/bldc/vbdrive/vbdrive.hpp>
#include "eeprom_guard.hpp"
#include <voltbro/utils.hpp>
#include "stm32g4xx_hal_tim.h"

#ifndef NDEBUG
// Keep failed preconditions inspectable without newlib's allocating stdio path.
const char* volatile assertion_file = nullptr;
const char* volatile assertion_expression = nullptr;
volatile int assertion_line = 0;
extern "C" [[noreturn]] void __assert_func(const char* file, int line, const char*, const char* expression) {
    assertion_file = file;
    assertion_line = line;
    assertion_expression = expression;
    if (htim1.Instance != nullptr) __HAL_TIM_MOE_DISABLE(&htim1);
    Error_Handler();
    for (;;) {}
}
#endif

static constexpr uint32_t SETUP_NODE_ID_MAX = CANARD_NODE_ID_MAX - 1U;

static CanardNodeID make_unconfigured_setup_node_id() {
    uint32_t hash = 2166136261UL;
    const uint32_t uid_words[3] = {
        HAL_GetUIDw0(),
        HAL_GetUIDw1(),
        HAL_GetUIDw2()
    };
    for (uint32_t word : uid_words) {
        for (uint8_t byte_index = 0; byte_index < 4; byte_index++) {
            hash ^= (word >> (byte_index * 8U)) & 0xFFU;
            hash *= 16777619UL;
        }
    }
    return static_cast<CanardNodeID>(1U + (hash % SETUP_NODE_ID_MAX));
}

extern "C" {
    // Setup allocates Cyphal shared ownership; runtime cannot grow the heap.
    bool global_allocation_lock = false;
}

void setup_cordic() {
    CORDIC_ConfigTypeDef cordic_config {
        .Function = CORDIC_FUNCTION_COSINE,
        .Scale = CORDIC_SCALE_0,
        .InSize = CORDIC_INSIZE_32BITS,
        .OutSize = CORDIC_OUTSIZE_32BITS,
        .NbWrite = CORDIC_NBWRITE_1,
        .NbRead = CORDIC_NBREAD_2,
        .Precision = CORDIC_PRECISION_6CYCLES
    };
    HAL_IMPORTANT(HAL_CORDIC_Configure(&hcordic, &cordic_config));
}

EEPROM eeprom(&hi2c2, 64, I2C_MEMADD_SIZE_16BIT);
EEPROM& get_eeprom() {
    return eeprom;
}
static STSPIN32G4 motor_gate_driver(&hi2c3, GpioPin(DRV_WAKE_GPIO_Port, DRV_WAKE_Pin));
static void sensor_spi_fault() {
    if (htim1.Instance) __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
}

// correct elec_offset will be set by apply_calibration
AS5047P motor_encoder(GpioPin(SPI1_CS0_GPIO_Port, SPI1_CS0_Pin), &hspi1, false, 0, sensor_spi_fault);
#ifdef VBDRIVE_NCV_DIAGNOSTICS
#include "ncv_service_probe.hpp"
#ifdef VBDRIVE_NCV_REPAIR_J3
#include "ncv_j3_repair.hpp"
using SensorBase = J3Repair;
#else
using SensorBase = InductiveSensor;
#endif
struct DiagnosticSensor : SensorBase {
    using SensorBase::SensorBase;
#ifdef VBDRIVE_NCV_PASSIVE
    [[noreturn]] void passive() {
        // No motor object, bridge initialization, serial dispatch or EEPROM writes.
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
        LL_SPI_Enable(spi->Instance);
        power_cycle();
        HAL_IMPORTANT(motor_encoder.init())
        start_cyphal();
        set_cyphal_mode(uavcan_node_Mode_1_0_MAINTENANCE);
        global_allocation_lock=true;
        CanardTransferID tid=0;
        uint32_t last=millis_32();
        for (;;) {
            cyphal_loop();
            reboot_to_bootloader_if_requested();
            const uint32_t now=millis_32();
            if (now-last<10) continue;
            last=now;
            motor_encoder.update_value(); // AS5047P replies lag one request.
            motor_encoder.update_value();
            uavcan_primitive_array_Natural16_1_0 msg{};
            ncv::pack_passive(msg.value.elements,now,motor_encoder.get_value(),
                (TIM1->BDTR & TIM_BDTR_MOE)!=0,[this](uint32_t tx) { return transfer(tx); });
            if (!spi_healthy() || !motor_encoder.healthy()) continue;
            msg.value.count=16;
            get_interface()->send_msg(&msg,3812,&tid,1000,CanardPriorityLow);
        }
    }
#endif
    [[gnu::cold]] void capture() {
#ifdef VBDRIVE_NCV_PROBE
        // Do not call motor->init(): its first-use path can program EEPROM.
        ncv_snapshot.error = 0xff10;
        if (TIM1->BDTR & TIM_BDTR_MOE) return;
        LL_SPI_Enable(spi->Instance);
        power_cycle();
        if (!snapshot(ncv_snapshot) || ncv_snapshot.error) {
            ncv_snapshot.error = 0xff11;
            return;
        }
        static_assert(ncv::Snapshot::count == 42);
        auto send = [this](uint32_t tx) { return transfer(tx); };
        ncv::probe(ncv_snapshot.replies, send);
        power_cycle();
        ncv::probe(ncv_snapshot.replies + 21, send);
        power_cycle();
        ncv_snapshot.error = spi_healthy() ? 0x5100 : 0xff12;
#else
        if (!has_started()) {
            ncv_snapshot.error = 0xffff;
            return;
        }
        HAL_Delay(20);
        if (!snapshot(ncv_snapshot)) spi_fault_latched.store(true);
#ifndef VBDRIVE_NCV_REPAIR_J3
        if (spi_healthy() && !(TIM1->BDTR & TIM_BDTR_MOE)) {
            static volatile uint32_t runtime_samples[8][6];
            for (auto& sample:runtime_samples) {
                ncv::read_runtime(sample,[this](uint32_t tx) { return transfer(tx); });
                HAL_Delay(100);
            }
        }
#endif
#ifdef VBDRIVE_NCV_REPAIR_J3
        if (spi_healthy())
            repair(ncv_snapshot, reinterpret_cast<const volatile uint32_t*>(UID_BASE),
                   (TIM1->BDTR & TIM_BDTR_MOE) != 0);
        else if (!ncv_snapshot.error)
            ncv_snapshot.error = 0xfffe;
        // The maintenance image cannot enable the drive, even after successful repair.
        spi_fault_latched.store(true);
#endif
#endif
    }
};
DiagnosticSensor inductive_sensor(
#else
InductiveSensor inductive_sensor(
#endif
    eeprom,
    IND_SENSOR_STATE_PLACEMENT,
    &hspi3,
    GpioPin(SPI3_CS_GPIO_Port, SPI3_CS_Pin),
    sensor_spi_fault
);
VBInverter motor_inverter(&hadc1, &hadc2);
alignas(4) static CalibrationData calibration_data;  // avoid stack overflow and misalignment issues for I2C EEPROM
static std::aligned_storage_t<sizeof(VBDrive), alignof(VBDrive)> motor_storage;
static VBDrive* motor = nullptr;
FocCycleSync foc_cycle_sync{SyncMode::Immediate};
MotorDisableDiagnostics motor_disable_diagnostics;

void reset_foc_cycle_session() {
    CRITICAL_SECTION({ foc_cycle_sync.reset_session(); })
}

VBDrive* get_motor() {
    return motor;
}

[[gnu::cold]] void create_motor(VBDriveConfig& config_data) {
    constexpr float voltage_limit = 50.0f;
    motor = new (&motor_storage) VBDrive(
        0.000025f,
        // Kalman filter for determining electric angle
        FiltersConfig {
            .expected_a = value_or_default(config_data.filter_a, parameter_default<float>(ParameterId::FLT_A)),
            .g1 = value_or_default(config_data.filter_g1, parameter_default<float>(ParameterId::FLT_G1)),
            .g2 = value_or_default(config_data.filter_g2, parameter_default<float>(ParameterId::FLT_G2)),
            .g3 = value_or_default(config_data.filter_g3, parameter_default<float>(ParameterId::FLT_G3)),
            .I_lpf_coefficient = value_or_default(config_data.I_lpf_coefficient, parameter_default<float>(ParameterId::I_LPF))
        },
        // Q Regulator
        PIDConfig {
            .multiplier = 1.0f,
            .kp = value_or_default(config_data.kp, parameter_default<float>(ParameterId::KP)),
            .ki = value_or_default(config_data.ki, parameter_default<float>(ParameterId::KI)),
            .kd = value_or_default(config_data.kd, parameter_default<float>(ParameterId::KD)),
            .integral_error_lim = voltage_limit,
            .max_output = voltage_limit,
            .min_output = -voltage_limit,
        },
        // D Regulator
        PIDConfig {
            .multiplier = 1.0f,
            .kp = value_or_default(config_data.kp, parameter_default<float>(ParameterId::KP)),
            .ki = value_or_default(config_data.ki, parameter_default<float>(ParameterId::KI)),
            .kd = value_or_default(config_data.kd, parameter_default<float>(ParameterId::KD)),
            .integral_error_lim = voltage_limit,
            .max_output = voltage_limit,
            .min_output = -voltage_limit,
        },
        // User-defined runtime config
        DriveRuntimeConfig {
            .user_current_limit = value_or_default(config_data.max_current, NAN),
            .user_torque_limit = value_or_default(config_data.max_torque, NAN),
            .user_speed_limit = value_or_default(config_data.max_speed, NAN),
            .user_position_lower_limit = value_or_default(config_data.min_angle, NAN),
            .user_position_upper_limit = value_or_default(config_data.max_angle, NAN),
            .user_angle_offset = value_or_default(config_data.angle_offset, parameter_default<float>(ParameterId::ANG_OFF)),
            .user_angle_direction = vbdrive_direction_multiplier(config_data.angle_direction)
        },
        // Built-in constant parameters
        DriveInfo {
            .torque_const = value_or_default(config_data.torque_const, parameter_default<float>(ParameterId::KT)),
            .max_current = value_or_default(config_data.rated_max_current, parameter_default<float>(ParameterId::RATED_MAX_CURRENT)),
            .max_torque = value_or_default(config_data.rated_max_torque, parameter_default<float>(ParameterId::RATED_MAX_TORQUE)),
            .stall_current = 6.0f,
            .stall_timeout = 3.0f,
            .stall_tolerance = 0.2f,
            .calibration_voltage = 0.2f,
            .en_pin = GpioPin(DRV_WAKE_GPIO_Port, DRV_WAKE_Pin),
            .common = {
                .ppairs = 14,
                .gear_ratio = value_or_default(
                    config_data.gear_ratio,
                    static_cast<uint8_t>(parameter_default<uint32_t>(ParameterId::GEAR)),
                    static_cast<uint8_t>(0)
                )
            }
        },
        &htim1,
        motor_encoder,
        motor_inverter,
        motor_gate_driver,
        inductive_sensor,
        config_data.angle_encoder
    );
    config_data.apply_servo_config();
    config_data.apply_temperature_config();
    HAL_Delay(100);
#ifndef VBDRIVE_NCV_PROBE
    motor->init();
#endif
}

bool is_able_to_calibrate() {
    auto& app_manager = get_app_manager();
    app_manager.service_temperature();
    if (!motor || motor->get_status() != VBDriveStatus::NOMINAL) return false;
    auto state = app_manager.get_state();
    return (
        state == CommandState::NOT_CALIBRATED ||
        state == CommandState::RUNNING
    );
}

static void report_calibration_progress(int done, int total) {
    serial_send_message("CALIBRATE %d/%d DONE\r\n", done, total+3);
}

[[gnu::cold]] bool do_calibrate() {
    auto& app_manager = get_app_manager();
    calibration_cancelled=false;
    app_manager.set_state(CommandState::CALIBRATING);
    // Drop any pending thermal auto-restart before entering isolated calibration.
    app_manager.set_motor_enabled(false);
    discard_serial_input();
    pause_cyphal_for_calibration();
    auto safe=[] {
        get_app_manager().service_temperature();
        return !calibration_cancelled && motor->get_status()==VBDriveStatus::NOMINAL;
    };
    auto start=[&] {
        if (!safe() || motor->set_state(true)!=HAL_OK) return false;
        HAL_Delay(6);
        return safe() && motor->is_on();
    };
    auto stop=[] { return motor->set_state(false)==HAL_OK && !motor->is_on(); };
    const bool success=[&] {
        ncv::Table prior, next;
        unsigned legacy=0;
        if (!stop()) return false;
        if (!inductive_sensor.read_table(prior,&legacy)) {
            serial_send_message("CALIBRATE: NCV read failed\r\n");
            return false;
        }
        if (!begin_output_calibration(eeprom,prior)) {
            serial_send_message("CALIBRATE: EEPROM staging failed\r\n");
            return false;
        }
        if (legacy && (!safe() || (TIM1->BDTR & TIM_BDTR_MOE) ||
            !inductive_sensor.repair_crc(prior,legacy))) {
            serial_send_message("CALIBRATE: NCV CRC recovery failed\r\n");
            return false;
        }
        calibration_data.reset();
        if (!start() || !motor->calibrate(calibration_data,cyphal_queue_buffer_shared,
            SHARED_BUFFER_SIZE,report_calibration_progress,safe) || !stop()) return false;
        motor->apply_calibration(calibration_data);
        static_assert(sizeof(ncv::Sweep)<=SHARED_BUFFER_SIZE);
        auto* sweep=new(cyphal_queue_buffer_shared) ncv::Sweep{};
        if (!start() || !motor->sweep_output(*sweep,&prior,safe) || !stop() ||
            !sweep->fit(next)) return false;
        report_calibration_progress(11,10);
        if (!safe() || !save_rotor(eeprom,calibration_data) || !safe() ||
            !inductive_sensor.write_table(next)) return false;
        report_calibration_progress(12,10);
        sweep=new(cyphal_queue_buffer_shared) ncv::Sweep{};
        ncv::Residual residual;
        if (!start() || !motor->sweep_output(*sweep,nullptr,safe) ||
            !stop() || !sweep->fit_residual(residual) || !safe() ||
            !save_residual(eeprom,residual) || !safe() || !calibration_ready(eeprom,true)) return false;
        inductive_sensor.residual=residual;
        return true;
    }();
    calibration_data.was_calibrated=success;
    if (!success) app_manager.set_motor_enabled(false);
    else report_calibration_progress(13,10);
    app_manager.set_state(success ? CommandState::RUNNING : CommandState::NOT_CALIBRATED);
    resume_cyphal_after_calibration();
    return success;
}

void apply_calibration() {
    if (calibration_data.type_id == 0) {  // uninitialized, try to read from EEPROM
        HAL_IMPORTANT(eeprom.read<CalibrationData>(&calibration_data, CALIBRATION_PLACEMENT))
    }
    if (!load_residual(eeprom,calibration_data,inductive_sensor.residual)) {
        auto& app_manager = get_app_manager();
        char warning_message[] = "Motor is not calibrated! Movement forbidden\n\r\0";
        serial_send_message(warning_message);
        app_manager.set_state(CommandState::NOT_CALIBRATED);
        motor->stop();
        return;
    }
    motor->apply_calibration(calibration_data);
}

void app() {
    profile_mark_stack();
    start_timers();
    eeprom.wait_until_available();
    if (!eeprom_layout_safe(eeprom)) {
        // Never enter ConfigManager or initialize the inductive sensor on an
        // unknown layout: both paths can otherwise overwrite irreplaceable data.
        serial_send_message("EEPROM layout unsupported; no writes\r\n");
        while (true) { HAL_Delay(1000); }
    }
    auto& app_manager = get_app_manager();
#ifdef VBDRIVE_NCV_PASSIVE
    auto& saved=app_manager.get_committed_config();
    if (eeprom.read(&saved,CONFIG_PLACEMENT)!=HAL_OK || !saved.are_required_params_set())
        Error_Handler();
    inductive_sensor.passive();
#endif
    app_manager.init();
    start_uart_recv_it();
    auto& config_data = app_manager.get_config();
    if (!app_manager.is_app_running() && config_data.are_required_params_set()) {
        config_data.base.was_configured = true;
        app_manager.set_state(CommandState::RUNNING);
    }

    if (!app_manager.is_app_running()) {
        // Bring up Cyphal even with blank EEPROM so config can be restored over CAN.
        if (config_data.base.node_id == 0) {
            config_data.base.node_id = make_unconfigured_setup_node_id();
        }
        start_cyphal();
        set_cyphal_mode(uavcan_node_Mode_1_0_MAINTENANCE);
        while (true) {
            process_serial();
            cyphal_loop();
            get_app_manager().persist_pending_config();
            reboot_to_bootloader_if_requested();
            if (app_manager.is_app_running()) {
                HAL_NVIC_SystemReset();
            }
        }
    }

    setup_cordic();
#ifdef VBDRIVE_NCV_DIAGNOSTICS
    // Refuse blank sensors before normal init could enter programming mode.
    InductiveSensor::State state{};
    if (eeprom.read(&state, IND_SENSOR_STATE_PLACEMENT) != 0 ||
        state.type_id != InductiveSensor::State::TYPE_ID || !state.was_programmed) {
        Error_Handler();
    }
    ncv_snapshot.programmed = state.was_programmed;
#endif
    create_motor(config_data.app);
#ifdef VBDRIVE_NCV_DIAGNOSTICS
    inductive_sensor.capture();
#endif
#if defined(VBDRIVE_NCV_REPAIR_J3) || defined(VBDRIVE_NCV_PROBE)
    // Keep only CAN reporting and the path back to VBBoot. Never start the PWM ISR.
    start_cyphal();
    set_cyphal_mode(uavcan_node_Mode_1_0_MAINTENANCE);
    global_allocation_lock = true;
    while (true) {
        cyphal_loop();
        reboot_to_bootloader_if_requested();
    }
#endif
    apply_calibration();
    motor->set_foc_point(FOCTarget{0});

    // Warm up
    for (uint8_t i = 0; i < 32; ++i) {
        motor->update();
    }

    start_cyphal();
    set_cyphal_mode(uavcan_node_Mode_1_0_OPERATIONAL);

    // Lock heap, no dynamic memory is used at runtime
    global_allocation_lock = true;

    // TIM1 already runs PWM/ADC. Enable only the internal compare interrupt:
    // HAL_TIM_OC_Start_IT would also enable MOE and energize the power stage.
    __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_CC4);
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC4);

    uint32_t temperature_time = millis_32() - 1U;
    while(true) {
        const uint32_t now = millis_32();
        if (now != temperature_time) {
            temperature_time = now;
            app_manager.service_temperature();
        }
        cyphal_loop();
        process_serial();
        get_app_manager().persist_pending_config();
        reboot_to_bootloader_if_requested();

        millis current_time = millis_32();
        monitor_loop(current_time);

    }
}

#define BOOT_REQUEST_MAGIC 0xB00710ADUL
void reboot_to_bootloader() {
    auto motor = get_motor();

    if (motor != nullptr) {
        motor->set_foc_point(FOCTarget{0});
        motor->stop();
    }

    (void)HAL_FDCAN_Stop(&hfdcan1);

    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    TAMP->BKP0R = BOOT_REQUEST_MAGIC;
    const auto& base = get_app_manager().get_committed_config().base;
    TAMP->BKP1R = (get_app_manager().get_node_id() & 0x7ffU) |
        (uint32_t{voltbro_can_nominal_prescaler(base.fdcan_nominal_baud)} << 11U) |
        (uint32_t{voltbro_can_data_prescaler(base.fdcan_data_baud)} << 19U) |
        (1UL << 27U) | (1UL << 28U);
    TAMP->BKP2R = 0U;
    HAL_PWR_DisableBkUpAccess();

    HAL_Delay(50);
    NVIC_SystemReset();
}

// Volatile is absolutely required here due to timer interrupt
// Otherwise HAL_Delay() will not work
static volatile uint64_t millis_k __attribute__ ((__aligned__(8))) = 0;

ImmediateTimerSnapshot immediate_timer_snapshot() {
    const uint32_t before = TIM2->CNT;
    const bool pending = (TIM2->SR & TIM_SR_UIF) != 0U;
    const uint32_t after = TIM2->CNT;
    return {after, pending || after < before};
}

extern "C" __attribute__((hot, optimize("O3"))) void main_callback() {
    auto& app_manager = get_app_manager();
    const auto sample = profile_main_begin();
    const auto timer = immediate_timer_snapshot();
    if (foc_cycle_sync.immediate_watchdog_expired(timer.tick, timer.wrap_pending)) {
        app_manager.set_motor_enabled(false, MotorDisableReason::SyncWatchdog);
    }
    // Service operations pause motor updates while thread mode changes hardware/config.
    if (app_manager.is_app_running() && !serial_deferred) {
        if (auto motor = get_motor()) {
            // Servo applies directly; only an armed Command 2.0 needs an IRQ timestamp.
            if (const auto applied = foc_cycle_sync.has_armed_command()
                    ? foc_cycle_sync.consume_armed(micros_64()) : std::nullopt) {
                const auto& target = applied->command.target;
                bool accepted = motor->get_status() == VBDriveStatus::NOMINAL;
                if (applied->phase == SyncPhase::Run) {
                    const bool enabled = accepted && motor->is_on();
                    accepted = enabled && motor->set_foc_point(FOCTarget{
                        .torque = target.torque, .angle = target.angle, .velocity = target.velocity,
                        .angle_kp = target.angle_kp, .velocity_kp = target.velocity_kp});
                    if (accepted) {
                        motor->set_current_regulator_params(applied->command.current_kp, applied->command.current_ki);
                    } else if (enabled) {
                        app_manager.set_motor_enabled(false, MotorDisableReason::InvalidFocPoint);
                    }
                }
                // PREPARE validates the barrier without energizing or changing the target.
                foc_cycle_sync.complete_apply(*applied, accepted);
            }
            motor->update();
        }
    } else if (!serial_deferred) {
        reset_foc_cycle_session();
    }
    profile_main_end(sample);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM7) {
        // <'++'/'+='/... expression of 'volatile'-qualified type is deprecated> - C++20
        CRITICAL_SECTION({ millis_k = millis_k + 1; })
        profile_millisecond();
    }
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        auto next = TIM2->CCR1 + 10000U;
        if (static_cast<int32_t>(next - TIM2->CNT) <= 0) next = TIM2->CNT + 10000U;
        TIM2->CCR1 = next;
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    }
}

micros __attribute__((hot)) micros_64() {
    micros snapshot;
    CRITICAL_SECTION({
        const auto counter_before = __HAL_TIM_GetCounter(&htim7);
        const bool pending = __HAL_TIM_GET_FLAG(&htim7, TIM_FLAG_UPDATE) != RESET;
        const auto counter_after = __HAL_TIM_GetCounter(&htim7);
        snapshot = compose_micros_snapshot(millis_k, counter_before, pending, counter_after);
    })
    return snapshot;
}

micros system_time() {
    // TODO: network-wide time sync
    return micros_64();
}

void start_timers() {
    profile_start();
    __HAL_TIM_SET_AUTORELOAD(&htim2, UINT32_MAX);
    TIM_OC_InitTypeDef led_compare{};
    led_compare.OCMode = TIM_OCMODE_TIMING;
    led_compare.Pulse = 10000U;
    HAL_IMPORTANT(HAL_TIM_OC_ConfigChannel(&htim2, &led_compare, TIM_CHANNEL_1));
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1);
    HAL_IMPORTANT(HAL_TIM_Base_Start_IT(&htim2));
    HAL_IMPORTANT(HAL_TIM_OC_Start_IT(&htim2, TIM_CHANNEL_1));
    HAL_TIM_Base_Start_IT(&htim7);
}

millis millis_32() {
    millis value;
    if (__HAL_TIM_GET_FLAG(&htim7, TIM_FLAG_UPDATE) == RESET) {
        CRITICAL_SECTION({ value = static_cast<millis>(millis_k); })
        return value;
    }
    // The TIM7 IRQ or a higher-priority poller may consume this tick before entry.
    CRITICAL_SECTION({
        if (__HAL_TIM_GET_FLAG(&htim7, TIM_FLAG_UPDATE) != RESET) {
            __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
            millis_k = millis_k + 1;
        }
        value = static_cast<millis>(millis_k);
    })
    return value;
}

void HAL_Delay(uint32_t delay) {
    millis wait_start = millis_32();
    while ((millis_32() - wait_start) < delay) {}
}

static_assert(CALIBRATION_PLACEMENT + sizeof(CalibrationData) <= IND_SENSOR_STATE_PLACEMENT);

static_assert(CONFIG_PLACEMENT + sizeof(DriveConfig) <= CALIBRATION_PLACEMENT ||
              CONFIG_PLACEMENT >= CALIBRATION_PLACEMENT + sizeof(CalibrationData), "Configuration overlaps calibration");
static_assert(CONFIG_PLACEMENT + sizeof(DriveConfig) <= IND_SENSOR_STATE_PLACEMENT ||
              CONFIG_PLACEMENT >= IND_SENSOR_STATE_PLACEMENT + sizeof(InductiveSensor::State), "Configuration overlaps inductive state");
