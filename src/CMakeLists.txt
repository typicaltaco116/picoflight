set(LINKED_LIBRARIES
    # pico-sdk libraries
    pico_stdlib
    hardware_i2c
    hardware_gpio
    hardware_pwm
    hardware_flash
    hardware_pio
)

set(SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/estimation/madgwick.c
    ${CMAKE_CURRENT_SOURCE_DIR}/estimation/lowpass.c
    ${CMAKE_CURRENT_SOURCE_DIR}/sensors/mpu6050.c
    ${CMAKE_CURRENT_SOURCE_DIR}/sensors/imu.c
    ${CMAKE_CURRENT_SOURCE_DIR}/rc/sbus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/rc/rcMixer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/actuators/pwm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/actuators/outputMixer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/actuators/dshotx4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/stability/pid.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/config.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/utilities.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/cli.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/shell.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/configHelpers.c
)

set(INCLUDES
    ${CMAKE_SOURCE_DIR}/include
)

add_library(picoflight_lib STATIC ${SOURCES})
target_include_directories(picoflight_lib PUBLIC ${INCLUDES})
target_link_libraries(picoflight_lib PUBLIC ${LINKED_LIBRARIES})
target_compile_options(picoflight_lib PUBLIC
    -Wall -Wextra
)

add_executable(picoflight 
    ${CMAKE_CURRENT_SOURCE_DIR}/main.c
)
target_link_libraries(picoflight PRIVATE picoflight_lib)
pico_enable_stdio_usb(picoflight 1)
pico_add_uf2_output(picoflight)

# Assemble PIO program.
set(PIO_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/pio/dshotx4.pio
)
pico_generate_pio_header(picoflight_lib ${PIO_SOURCES})
