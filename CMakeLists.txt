cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(knight_pico_dac C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# Hasilkan program PIO I2S (Philips Standard 32-bit/channel) otomatis saat build
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/i2s.pio "
.program i2s_out
.side_set 2

.wrap_target
    set x, 30          side 0b01
left_loop:
    out pins, 1        side 0b00
    jmp x-- left_loop  side 0b01
    out pins, 1        side 0b10

    set x, 30          side 0b11
right_loop:
    out pins, 1        side 0b10
    jmp x-- right_loop side 0b11
    out pins, 1        side 0b00
.wrap
")

add_executable(knight_pico_dac
    main.c
    usb_descriptors.c
)

pico_generate_pio_header(knight_pico_dac ${CMAKE_CURRENT_BINARY_DIR}/i2s.pio)

target_include_directories(knight_pico_dac PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_compile_definitions(knight_pico_dac PRIVATE
    CFG_TUSB_MCU=OPT_MCU_RP2040
    CFG_TUSB_OS=OPT_OS_NONE
)

target_link_libraries(knight_pico_dac PRIVATE
    pico_stdlib
    pico_multicore
    hardware_pio
    hardware_dma
    hardware_pwm
    hardware_i2c
    hardware_flash
    hardware_sync
    hardware_clocks
    tinyusb_device
    tinyusb_board
    m
)

# Matikan stdio USB bawaan agar tidak bentrok dengan USB Audio Class 2.0 + WebUSB
pico_enable_stdio_usb(knight_pico_dac 0)
pico_enable_stdio_uart(knight_pico_dac 0)

# Hasilkan file firmware .uf2 siap flash
pico_add_extra_outputs(knight_pico_dac)
