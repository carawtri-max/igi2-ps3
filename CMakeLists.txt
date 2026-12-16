cmake_minimum_required(VERSION 3.16)
project(igi2_ps3 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(PS3DK_DIR "$ENV{PS3DK}")
if(NOT PS3DK_DIR)
    set(PS3DK_DIR "/opt/ps3dk-src/stage/ps3dev/ps3dk")
endif()

include_directories(
    ${CMAKE_SOURCE_DIR}/runtime/include
    ${PS3DK_DIR}/ppu/include
)

link_directories(
    ${PS3DK_DIR}/ppu/lib
)

file(GLOB RUNTIME_SRCS  "${CMAKE_SOURCE_DIR}/runtime/src/*.c")
file(GLOB SHIM_SRCS     "${CMAKE_SOURCE_DIR}/shim/src/*.c")
file(GLOB PLATFORM_SRCS "${CMAKE_SOURCE_DIR}/platform/ps3/*.c")

add_executable(igi2.elf
    ${RUNTIME_SRCS}
    ${SHIM_SRCS}
    ${PLATFORM_SRCS}
)

target_compile_options(igi2.elf PRIVATE
    -O3 -mcpu=cell -maltivec -Wall -Wextra -Wno-unused-parameter
)

target_link_libraries(igi2.elf PRIVATE
    rsx
    gcm_sys
    audio
    io
    sysutil
    sysmodule
    lv2
    m
)
