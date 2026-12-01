cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME ELENA_Mk1_FW_V1)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# FreeRTOS kernel, vendored (not managed by CubeMX)
set(FREERTOS_DIR      ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS)
set(FREERTOS_PORT_DIR ${FREERTOS_DIR}/portable/GCC/ARM_CM33_NTZ/non_secure)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    App/bsp/bsp.c
    App/bsp/bsp_dbg.c
    App/bsp/bsp_fault.c
    App/bsp/bsp_leds.c
    App/bsp/bsp_reset.c
    App/bsp/bsp_time.c
    App/bsp/watchdog.c

    # L2 bus drivers
    App/drivers/bus/can_bus.c
    App/drivers/bus/crc_hw.c
    App/drivers/bus/crc_sw.c
    App/drivers/bus/hal_callbacks.c
    App/drivers/bus/spi_bus.c
    App/drivers/bus/uart_dma.c

    # L3 device drivers
    App/drivers/dev/icm42688.c
    App/drivers/dev/unidrive.c
    App/drivers/dev/unidrive_proto.c

    # OS glue and application
    App/os/rtos_hooks.c
    App/app/app_main.c
    App/app/bringup_shell.c
    App/app/can_rx_task.c
    App/app/imu_task.c
    App/app/selftest.c
    App/app/status_led.c
    App/app/link_app.c
    App/app/control_task.c
    App/control/ctl_core.c
    App/app/link_console.c
    App/comms/spi_proto.c
    App/comms/spi_link.c
    App/comms/params.c
    App/comms/params_flash.c

    # FreeRTOS V11.1.0 kernel, port ARM_CM33_NTZ (non-secure, no TrustZone), heap_4
    ${FREERTOS_DIR}/tasks.c
    ${FREERTOS_DIR}/queue.c
    ${FREERTOS_DIR}/list.c
    ${FREERTOS_DIR}/timers.c
    ${FREERTOS_DIR}/event_groups.c
    ${FREERTOS_DIR}/stream_buffer.c
    ${FREERTOS_DIR}/portable/MemMang/heap_4.c
    ${FREERTOS_PORT_DIR}/port.c
    ${FREERTOS_PORT_DIR}/portasm.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    App/Inc
    App/bsp
    App/drivers/bus
    App/drivers/dev
    App/os
    App/app
    App/comms
    App/control
    ${FREERTOS_DIR}/include
    ${FREERTOS_PORT_DIR}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    m
)
