cmake_minimum_required(VERSION 3.16)
project(igi2_ps3 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(PREBUILT_RECOMP_LIB "" CACHE FILEPATH "Path to prebuilt libigi2_recomp.a")

file(GLOB RUNTIME_SRCS  "${CMAKE_CURRENT_SOURCE_DIR}/runtime/src/*.c")
file(GLOB SHIM_SRCS     "${CMAKE_CURRENT_SOURCE_DIR}/shim/src/*.c")
file(GLOB PLATFORM_SRCS "${CMAKE_CURRENT_SOURCE_DIR}/platform/ps3/*.c")

add_executable(igi2.elf
    ${RUNTIME_SRCS}
    ${SHIM_SRCS}
    ${PLATFORM_SRCS}
)

target_include_directories(igi2.elf PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/runtime/include"
    "/opt/ps3dk-src/stage/ps3dev/ps3dk/ppu/include"
)

target_compile_options(igi2.elf PRIVATE -O3 -mcpu=cell -mtune=cell -mno-multiple -mno-update -fno-strict-aliasing -ffunction-sections -fdata-sections -fno-math-errno -fno-trapping-math -fno-signed-zeros -freciprocal-math -fassociative-math -fomit-frame-pointer -DNDEBUG -Wall -Wextra)
set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/runtime/src/recomp_rt.c" PROPERTIES COMPILE_OPTIONS "-fno-associative-math;-fno-reciprocal-math;-fsigned-zeros")
target_link_options(igi2.elf PRIVATE -Wl,--gc-sections -Wl,-u,g_igi2_hle_trampolines)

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
