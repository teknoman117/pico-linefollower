cmake_minimum_required(VERSION 3.20)

add_executable(linefollower
    main.c
)

# Add pico_stdlib library which aggregates commonly used features
target_link_libraries(linefollower PRIVATE
    hardware_adc
    hardware_spi
    hardware_pwm
    pico_cyw43_arch_none
    pico_multicore
    pico_stdlib
)

pico_enable_stdio_usb(linefollower 1)
#pico_enable_stdio_usb(linefollower 0)
#pico_enable_stdio_uart(linefollower 1)

# create map/bin/hex/uf2 file in addition to ELF.
pico_add_extra_outputs(linefollower)
