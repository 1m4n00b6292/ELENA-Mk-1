# PC unit tests for hardware-independent firmware code. Needs a host C compiler (gcc, clang or MSVC),
# not the ARM toolchain. From the project root:
#   cmake -S tests/host -B build-host
#   cmake --build build-host
#   ctest --test-dir build-host --output-on-failure
cmake_minimum_required(VERSION 3.22)
project(elena_host_tests C)
set(CMAKE_C_STANDARD 11)

set(FW_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
enable_testing()

add_executable(test_crc test_crc.c ${FW_ROOT}/App/drivers/bus/crc_sw.c)
target_include_directories(test_crc PRIVATE ${FW_ROOT}/App/drivers/bus)
if(NOT MSVC)
    target_compile_options(test_crc PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME crc COMMAND test_crc)

add_executable(test_unidrive test_unidrive.c ${FW_ROOT}/App/drivers/dev/unidrive_proto.c ${FW_ROOT}/App/drivers/bus/crc_sw.c)
target_include_directories(test_unidrive PRIVATE ${FW_ROOT}/App/drivers/bus ${FW_ROOT}/App/drivers/dev)
if(NOT MSVC)
    target_compile_options(test_unidrive PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME unidrive COMMAND test_unidrive)

add_executable(test_spi_proto test_spi_proto.c ${FW_ROOT}/App/comms/spi_proto.c ${FW_ROOT}/App/drivers/bus/crc_sw.c)
target_include_directories(test_spi_proto PRIVATE ${FW_ROOT}/App/drivers/bus ${FW_ROOT}/App/comms)
if(NOT MSVC)
    target_compile_options(test_spi_proto PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME spi_proto COMMAND test_spi_proto)

add_executable(test_params test_params.c ${FW_ROOT}/App/comms/params.c ${FW_ROOT}/App/drivers/bus/crc_sw.c)
target_include_directories(test_params PRIVATE ${FW_ROOT}/App/drivers/bus ${FW_ROOT}/App/comms)
if(NOT MSVC)
    target_compile_options(test_params PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME params COMMAND test_params)

add_executable(test_ctl test_ctl.c ${FW_ROOT}/App/control/ctl_core.c)
target_include_directories(test_ctl PRIVATE ${FW_ROOT}/App/control)
if(NOT MSVC)
    target_compile_options(test_ctl PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_ctl m)
endif()
add_test(NAME ctl COMMAND test_ctl)
