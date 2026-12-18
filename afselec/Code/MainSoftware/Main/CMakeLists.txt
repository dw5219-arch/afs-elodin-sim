# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================

# Configure the custom RP2350B board before importing the Pico SDK.
set(PICO_BOARD_PATH ${CMAKE_CURRENT_LIST_DIR}/include/boards)
set(PICO_BOARD rp2350b_16mb CACHE STRING "Board type")
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards CACHE STRING "PICO board header directories" FORCE)

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(Main C CXX ASM)

set(PICO_CXX_ENABLE_EXCEPTIONS 1)
set(PICO_CXX_ENABLE_RTTI 1)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Always optimize (also in a Debug configuration, which would otherwise build at -Og): the
# navigation filter's 15x15 matrix code runs several times slower unoptimized, and that limits how
# many sensor samples per second it can take. Comes after -Og on the command line, so it wins.
add_compile_options(-O2)

# Add executable. Default name is the project name, version 0.1

add_executable(Main
        Main.cpp
        src/system/boot.cpp
        src/system/devices.cpp
        src/system/shared.cpp
        src/system/aux_sensors.cpp
        src/system/serial_in.cpp
        src/system/leds.cpp
        src/speed_test/speed_test.cpp
        src/speed_test/speed_test_nav.cpp
        src/nav/loop.cpp
        src/nav/nav_logger.cpp
        src/nav/telemetry.cpp
        src/flight/flight_state.cpp
        src/flight/roll_test.cpp
        src/flight/roll_control.cpp
        src/flight/pad_indicator.cpp
        src/servo/servo.cpp
        src/servo/servo_tune.cpp
        src/mag_cal/mag_cal.cpp
        src/mag_cal/mag_fit.cpp
        )

# Run from RAM: the whole program is copied from flash at boot. From flash, both cores share a 16 kB
# instruction cache (core 0: drivers + filter, core 1: SD card + CSV formatting) and every miss
# waits on the QSPI flash, which slows the sensor/filter loop a lot. Code + data fit in the 520 kB.
pico_set_binary_type(Main copy_to_ram)

pico_set_program_name(Main "Main")
pico_set_program_version(Main "0.1")

# Generate PIO header
pico_generate_pio_header(Main ${CMAKE_CURRENT_LIST_DIR}/blink.pio)

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(Main 1)
pico_enable_stdio_usb(Main 0)

# Add the standard library to the build
target_link_libraries(Main
        pico_stdlib)

# Add the standard include files to the build
target_include_directories(Main PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/src/system
        ${CMAKE_CURRENT_LIST_DIR}/src/speed_test
        ${CMAKE_CURRENT_LIST_DIR}/src/nav
        ${CMAKE_CURRENT_LIST_DIR}/src/flight
        ${CMAKE_CURRENT_LIST_DIR}/src/servo
        ${CMAKE_CURRENT_LIST_DIR}/src/mag_cal
        ${CMAKE_CURRENT_LIST_DIR}/include
)

# Add any user requested libraries
target_link_libraries(Main 
        hardware_spi
        hardware_i2c
        hardware_dma
        hardware_pio
        hardware_pwm
        hardware_interp
        hardware_timer
        hardware_watchdog
        hardware_clocks
        )

# Driver libraries (lib/)
add_subdirectory(lib)
set(AFS_LIBS
        ICM45686
        MS5611
        MMC5983MA
        KX134
        TMP117
        INA219
        SDCard
        FreeRTOS
        EKF
        RFM95W
        Telemetry
        ICM45686_test
        MS5611_test
        MMC5983MA_test
        KX134_test
        TMP117_test
        INA219_test
        SDCard_test
        FreeRTOS_test
        EKF_test
        RFM95W_test
        )
target_link_libraries(Main ${AFS_LIBS})

pico_add_extra_outputs(Main)

