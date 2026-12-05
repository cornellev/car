# the teleop board: one firmware for every use (README.md). It boots in vehicle mode, every safety
# check on; bench and calibration are run-time modes a host asks for while the car is stopped
# (src/mode.h). J11 serves a host (Pi or Jetson) or a wired gamepad, whichever is plugged in.
# not add_board(): that builds one main.cpp, and this is C with TinyUSB in both roles
# the .uf2 lands in build/src/teleop_board/, where `just flash teleop_board` looks

add_executable(teleop_board
    main.c
    src/ackermann.c
    src/gamepad.c
    src/gamepad_control.c
    src/hal.c
    src/mode.c
    src/pid.c
    src/protocol.c
    src/rpm.c
    src/stepper.c
    src/usb_port.c
    src/vehicle.c
)
# src/usb/tusb_config.h enables both TinyUSB roles; it is found before pico_stdio_usb's
# device-only one
target_include_directories(teleop_board PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/usb)
target_compile_options(teleop_board PRIVATE -Wall -Wextra)
# tinyusb_host_base, not tinyusb_host: the latter marks the build as host-only, and stdio_usb
# and its 1200-baud reset then switch themselves off
target_link_libraries(teleop_board PRIVATE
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
target_compile_definitions(teleop_board PRIVATE
    # drop telemetry after 1 ms of a full usb buffer instead of the default 500 ms, which would
    # stall the control loop whenever the host isn't reading (same as merceves)
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000
    # usb_port.c starts and stops TinyUSB around stdio_usb
    PICO_STDIO_USB_ENABLE_TINYUSB_INIT=0
    PICO_STDIO_USB_DEINIT_DELAY_MS=0
    # merceves is a Pico too: a name of its own lets the host tell the two apart
    # (auto/teleop_board finds it by this; on linux it's /dev/serial/by-id/*Teleop_Board*)
    "USBD_PRODUCT=\"CEV Teleop Board\"")
set_target_properties(teleop_board PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/src/teleop_board
    # pico_add_uf2_output() writes the .uf2 here
    ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/src/teleop_board)
pico_enable_stdio_uart(teleop_board 0)
pico_enable_stdio_usb(teleop_board 1)
pico_add_extra_outputs(teleop_board)
# fail the build if the firmware links the heap allocator, like add_board()
add_custom_command(TARGET teleop_board POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:teleop_board>
            -P ${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/forbid_heap.cmake)
