# Ground station: Raspberry Pi Pico 2 + RFM95W, receives the flight computer's telemetry and prints
# it for a serial plotter over USB.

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
set(PICO_BOARD pico2 CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(GroundStation C CXX ASM)

pico_sdk_init()

add_executable(GroundStation main.cpp)

pico_set_program_name(GroundStation "GroundStation")
pico_set_program_version(GroundStation "0.1")

# Output over the Pico's USB port (shows up as a COM port)
pico_enable_stdio_uart(GroundStation 0)
pico_enable_stdio_usb(GroundStation 1)

# The radio driver and the packet format are shared with the flight computer, so both ends
# always agree on the format
set(FLIGHT_LIB ${CMAKE_CURRENT_LIST_DIR}/../MainSoftware/Main/lib)
add_subdirectory(${FLIGHT_LIB}/RFM95W ${CMAKE_BINARY_DIR}/RFM95W)
add_subdirectory(${FLIGHT_LIB}/Telemetry ${CMAKE_BINARY_DIR}/Telemetry)

target_include_directories(GroundStation PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(GroundStation pico_stdlib RFM95W Telemetry)

pico_add_extra_outputs(GroundStation)
