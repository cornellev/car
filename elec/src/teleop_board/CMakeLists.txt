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
set(PICO_BOARD pico CACHE STRING "Board type")

cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
if(NOT DEFINED PICO_SDK_PATH)
    message(FATAL_ERROR "Set PICO_SDK_PATH to your local Raspberry Pi Pico SDK checkout.")
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(andre_rp2040_controller C CXX ASM)
pico_sdk_init()

set(CONTROLLER_SOURCES
    main.c
    src/ackermann.c
    src/crc32.c
    src/hal.c
    src/pid.c
    src/protocol.c
    src/rpm.c
    src/stepper.c
    src/vehicle.c
)

# andre_rp2040_controller is the vehicle firmware. The _bench build turns off
# the throttle interlocks and runs steering and brake open loop (BENCH_MODE in
# config.h); it is for bench checks only. The _calibrate build is for the Pi's
# calibrate.py: no throttle, brake held, steering jog (CALIBRATE_MODE).
foreach(target andre_rp2040_controller andre_rp2040_controller_bench
        andre_rp2040_controller_calibrate)
    add_executable(${target} ${CONTROLLER_SOURCES})
    target_include_directories(${target} PRIVATE src)
    target_link_libraries(${target}
        pico_stdlib
        hardware_adc
        hardware_clocks
        hardware_pwm
        hardware_sync
        hardware_watchdog
        m
    )
    target_compile_options(${target} PRIVATE -Wall -Wextra)

    pico_enable_stdio_usb(${target} 1)
    pico_enable_stdio_uart(${target} 0)
    pico_add_extra_outputs(${target})
endforeach()
target_compile_definitions(andre_rp2040_controller_bench PRIVATE BENCH_MODE=1)
target_compile_definitions(andre_rp2040_controller_calibrate PRIVATE CALIBRATE_MODE=1)
# The _gamepad build is the bench firmware (BENCH_MODE) that also takes a wired
# USB gamepad in place of the Pi (GAMEPAD_MODE): the native USB port switches
# between a CDC device for the Pi and a TinyUSB host for the pad, whichever is
# plugged in (src/usb_port.c).
add_executable(andre_rp2040_controller_gamepad
    ${CONTROLLER_SOURCES}
    src/gamepad.c
    src/gamepad_control.c
    src/usb_port.c
)
# src/usb/tusb_config.h enables both TinyUSB roles; it is found before
# pico_stdio_usb's device-only one.
target_include_directories(andre_rp2040_controller_gamepad PRIVATE src src/usb)
# tinyusb_host_base, not tinyusb_host: the latter marks the build as
# host-only, and stdio_usb and its 1200-baud reset then switch themselves off.
target_link_libraries(andre_rp2040_controller_gamepad
    pico_stdlib
    hardware_adc
    hardware_clocks
    hardware_pwm
    hardware_sync
    hardware_watchdog
    tinyusb_host_base
    tinyusb_common
    m
)
target_compile_options(andre_rp2040_controller_gamepad PRIVATE -Wall -Wextra)
# usb_port.c starts and stops TinyUSB around stdio_usb.
target_compile_definitions(andre_rp2040_controller_gamepad PRIVATE BENCH_MODE=1 GAMEPAD_MODE=1
    PICO_STDIO_USB_ENABLE_TINYUSB_INIT=0 PICO_STDIO_USB_DEINIT_DELAY_MS=0)
pico_enable_stdio_usb(andre_rp2040_controller_gamepad 1)
pico_enable_stdio_uart(andre_rp2040_controller_gamepad 0)
pico_add_extra_outputs(andre_rp2040_controller_gamepad)
