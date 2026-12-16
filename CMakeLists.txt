cmake_minimum_required(VERSION 3.16)
project(igi2_ps3 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(PREBUILT_RECOMP_LIB "" CACHE FILEPATH "Path to prebuilt libigi2_recomp.a")
set(RECOMP_INCLUDE_DIR  "" CACHE PATH     "Path to recomp_cache/include")

file(GLOB RUNTIME_SRCS  "${CMAKE_CURRENT_SOURCE_DIR}/runtime/src/*.c")
file(GLOB SHIM_SRCS     "${CMAKE_CURRENT_SOURCE_DIR}/shim/src/*.c")
file(GLOB PLATFORM_SRCS "${CMAKE_CURRENT_SOURCE_DIR}/platform/ps3/*.c")

add_executable(igi2.elf
    ${RUNTIME_SRCS}
    ${SHIM_SRCS}
    ${PLATFORM_SRCS}
)

if(RECOMP_INCLUDE_DIR AND EXISTS "${RECOMP_INCLUDE_DIR}/recomp.h")
    target_include_directories(igi2.elf PRIVATE "${RECOMP_INCLUDE_DIR}")
endif()

target_include_directories(igi2.elf PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/runtime/include"
    "/opt/ps3dk-src/stage/ps3dev/ps3dk/ppu/include"
)

target_compile_options(igi2.elf PRIVATE -O2 -Wall -Wextra)

if(PREBUILT_RECOMP_LIB AND EXISTS "${PREBUILT_RECOMP_LIB}")
    message(STATUS "Linking prebuilt recompiled library: ${PREBUILT_RECOMP_LIB}")
    target_link_libraries(igi2.elf PRIVATE "${PREBUILT_RECOMP_LIB}")
endif()

target_link_libraries(igi2.elf PRIVATE
    rsx
    gcm_sys
    io
    audio
    sysutil
    sysmodule
    m
)
