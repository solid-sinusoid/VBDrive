set(service VBDriveEepromService)
add_executable(${service} EXCLUDE_FROM_ALL
    Service/main.cpp Service/board.c startup_stm32g431xx.s
    Core/Src/i2c.c Core/Src/stm32g4xx_hal_msp.c
    VBBoot/App/fdcan_msp.c VBBoot/App/state_manager.c)
target_link_libraries(${service} PRIVATE STM32_Drivers)
target_include_directories(${service} PRIVATE VBBoot/App Drivers/libvoltbro)
target_compile_definitions(${service} PRIVATE BOOTLOADER_FDCAN_ID_FORMAT_EXTENDED)
target_compile_options(${service} PRIVATE -Os -Werror)
target_link_options(${service} PRIVATE "LINKER:-Map=${service}.map")

if(DEFINED VBDRIVE_EEPROM_REPAIR_UID OR DEFINED VBDRIVE_EEPROM_REFERENCE)
    string(LENGTH "${VBDRIVE_EEPROM_REPAIR_UID}" uid_len)
    if(NOT uid_len EQUAL 24 OR NOT VBDRIVE_EEPROM_REPAIR_UID MATCHES "^[0-9a-fA-F]+$"
       OR NOT EXISTS "${VBDRIVE_EEPROM_REFERENCE}")
        message(FATAL_ERROR "Repair requires both a 12-byte hex UID and an EEPROM reference file")
    endif()
    # Hash and embed the same snapshot. The approved pair is checked at compile time.
    set(snapshot "${CMAKE_CURRENT_BINARY_DIR}/service-reference.bin")
    configure_file("${VBDRIVE_EEPROM_REFERENCE}" "${snapshot}" COPYONLY)
    file(SIZE "${snapshot}" bytes)
    if(NOT bytes EQUAL 8768)
        message(FATAL_ERROR "Expected an 8768-byte EEPROM image")
    endif()
    file(SHA256 "${snapshot}" digest)
    file(READ "${snapshot}" image HEX)
    string(REGEX REPLACE "(..)" "0x\\1," image "${image}")
    string(REGEX REPLACE "(..)" "0x\\1," uid "${VBDRIVE_EEPROM_REPAIR_UID}")
    configure_file(Service/reference.hpp.in service-reference.hpp @ONLY)
    target_include_directories(${service} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
    target_compile_definitions(${service} PRIVATE EEPROM_REPAIR)
endif()

add_custom_command(TARGET ${service} POST_BUILD
    BYPRODUCTS ${service}.hex ${service}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${service}> ${service}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xff $<TARGET_FILE:${service}> ${service}.bin)
