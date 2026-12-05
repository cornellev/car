# the teleop board: four builds of the same C firmware (README.md)
#   teleop_board            vehicle firmware, every safety check on. The only one to drive on
#   teleop_board_bench      BENCH_MODE: throttle interlocks off, steering and brake open loop
#   teleop_board_calibrate  CALIBRATE_MODE: for pi/calibrate.py; no throttle, brake held, steering jog
#   teleop_board_gamepad    the bench firmware that also takes a wired USB gamepad on J11
# not add_board(): that builds one main.cpp, this is C with four variants
# each variant's .uf2 lands in build/src/<variant>/, where `just flash <variant>` looks

set(teleop_board_sources
    main.c
    src/ackermann.c
    src/hal.c
    src/pid.c
    src/protocol.c
    src/rpm.c
    src/stepper.c
    src/vehicle.c
)

function(add_teleop_board_variant variant)
    target_include_directories(${variant} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_options(${variant} PRIVATE -Wall -Wextra)
    # drop telemetry after 1 ms of a full usb buffer instead of the default 500 ms, which would
    # stall the control loop whenever the host isn't reading (same as merceves)
    target_compile_definitions(${variant} PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000)
    set_target_properties(${variant} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/src/${variant}
        # pico_add_uf2_output() writes the .uf2 here
        ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/src/${variant})
    pico_enable_stdio_uart(${variant} 0)
    pico_enable_stdio_usb(${variant} 1)
    pico_add_extra_outputs(${variant})
    # fail the build if the firmware links the heap allocator, like add_board()
    add_custom_command(TARGET ${variant} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${variant}>
                -P ${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/forbid_heap.cmake)
endfunction()

set(teleop_board_libraries
    pico_stdlib
    hardware_adc
    hardware_clocks
    hardware_pwm
    hardware_sync
    hardware_watchdog
    m
)

foreach(variant teleop_board teleop_board_bench teleop_board_calibrate)
    add_executable(${variant} ${teleop_board_sources})
    target_link_libraries(${variant} PRIVATE ${teleop_board_libraries})
    add_teleop_board_variant(${variant})
endforeach()
target_compile_definitions(teleop_board_bench PRIVATE BENCH_MODE=1)
target_compile_definitions(teleop_board_calibrate PRIVATE CALIBRATE_MODE=1)

# the native USB port switches between a CDC device for the host and a TinyUSB host for the pad,
# whichever is plugged in (src/usb_port.c)
add_executable(teleop_board_gamepad
    ${teleop_board_sources}
    src/gamepad.c
    src/gamepad_control.c
    src/usb_port.c
)
# src/usb/tusb_config.h enables both TinyUSB roles; it is found before pico_stdio_usb's
# device-only one
target_include_directories(teleop_board_gamepad PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/usb)
# tinyusb_host_base, not tinyusb_host: the latter marks the build as host-only, and stdio_usb
# and its 1200-baud reset then switch themselves off
target_link_libraries(teleop_board_gamepad PRIVATE
    ${teleop_board_libraries}
    tinyusb_host_base
    tinyusb_common
)
# usb_port.c starts and stops TinyUSB around stdio_usb
target_compile_definitions(teleop_board_gamepad PRIVATE BENCH_MODE=1 GAMEPAD_MODE=1
    PICO_STDIO_USB_ENABLE_TINYUSB_INIT=0 PICO_STDIO_USB_DEINIT_DELAY_MS=0)
add_teleop_board_variant(teleop_board_gamepad)
