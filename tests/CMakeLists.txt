cmake_minimum_required(VERSION 3.22)
project(vbdrive_foc_cycle_sync_tests LANGUAGES CXX)

enable_testing()

add_executable(test_ncv test_ncv.cpp)
target_include_directories(test_ncv PRIVATE ../Drivers/libvoltbro)
target_compile_features(test_ncv PRIVATE cxx_std_20)
target_compile_options(test_ncv PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME ncv_snapshot COMMAND test_ncv)

add_executable(test_foc_cycle_sync
    test_foc_cycle_sync.cpp
    ../App/foc_cycle_sync.cpp
)
target_compile_features(test_foc_cycle_sync PRIVATE cxx_std_20)
target_compile_options(test_foc_cycle_sync PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_test(NAME foc_cycle_sync COMMAND test_foc_cycle_sync)

add_executable(test_monotonic_micros
    test_monotonic_micros.cpp
)
target_compile_features(test_monotonic_micros PRIVATE cxx_std_20)
target_compile_options(test_monotonic_micros PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_test(NAME monotonic_micros COMMAND test_monotonic_micros)

add_executable(test_disable_diagnostics
    test_disable_diagnostics.cpp
)
target_compile_features(test_disable_diagnostics PRIVATE cxx_std_20)
target_compile_options(test_disable_diagnostics PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_test(NAME disable_diagnostics COMMAND test_disable_diagnostics)

add_executable(test_fdcan_tx_policy
    test_fdcan_tx_policy.cpp
)
target_compile_features(test_fdcan_tx_policy PRIVATE cxx_std_20)
target_compile_options(test_fdcan_tx_policy PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_test(NAME fdcan_tx_policy COMMAND test_fdcan_tx_policy)

foreach(name IN ITEMS bounded encoder)
    add_executable(test_spi_${name} test_spi_${name}.cpp)
    target_compile_features(test_spi_${name} PRIVATE cxx_std_20)
    target_compile_definitions(test_spi_${name} PRIVATE STM32G4)
    target_include_directories(test_spi_${name} PRIVATE spi-fake ../Drivers/libvoltbro)
    target_compile_options(test_spi_${name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
endforeach()
foreach(scenario IN ITEMS normal buffer only_fail buffer_fail busy tx rx fifo finish clock)
    add_test(NAME spi_${scenario} COMMAND test_spi_bounded ${scenario})
endforeach()
add_test(NAME spi_encoder_fault COMMAND test_spi_encoder)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME calibration_protection COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/thermal_protection.py)
add_test(NAME calibration_storage COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/eeprom_migration.py)
add_test(NAME calibration_serial COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/parameter_interfaces.py)
add_test(NAME ncv_program COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/ncv_program.py)
add_test(NAME ncv_pwl COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/ncv_pwl.py)
add_test(NAME position_bench COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/position_bench.py)
add_test(NAME spi_start_gate COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/spi_start_gate.py)
add_test(NAME spi_foc_propagation COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/spi_foc_propagation.py)
add_test(NAME tim2_led COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tim2_led.py)
add_test(NAME fdcan_timestamp_config COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/fdcan_timestamp_config.py)
add_test(NAME fdcan_rx_priority COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cyphal_rx.py)
add_test(NAME fdcan_tx_provider COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cyphal_tx.py)
add_test(NAME cyphal_telemetry COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cyphal_telemetry.py)
add_test(NAME synchronized_control COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/synchronized_control.py)
add_test(NAME cyphal_lifecycle COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cyphal_lifecycle.py)
add_test(NAME cyphal_subjects COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cyphal_subjects.py)
add_test(NAME servo_can_guard COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/servo_can_guard.py)

add_executable(test_eeprom_service eeprom_service.cpp)
target_compile_features(test_eeprom_service PRIVATE cxx_std_20)
target_compile_options(test_eeprom_service PRIVATE -Wall -Wextra -Wpedantic -Werror -UNDEBUG)
add_test(NAME eeprom_service COMMAND test_eeprom_service)
add_test(NAME eeprom_recovery_host COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/eeprom_recovery_host.py)
