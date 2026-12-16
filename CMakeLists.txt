cmake_minimum_required(VERSION 3.16)
project(igi2_ps3 C)

set(CMAKE_C_STANDARD 11)

set(PS3DEV "$ENV{PS3DEV}")
set(PSL1GHT "$ENV{PSL1GHT}")

include_directories(
    ${CMAKE_SOURCE_DIR}/runtime/include
    ${PSL1GHT}/ppu/include
    ${PS3DEV}/portlibs/ppu/include
)
link_directories(
    ${PSL1GHT}/ppu/lib
    ${PS3DEV}/portlibs/ppu/lib
)

# 1) libigi2_recomp.a: Use GitHub Actions cache if present, else build with -Os
set(PREBUILT_RECOMP_LIB "" CACHE FILEPATH "Cached libigi2_recomp.a path")
file(GLOB RECOMP_GENERATED_C "${CMAKE_SOURCE_DIR}/recomp_out/*.c")

if(PREBUILT_RECOMP_LIB AND EXISTS "${PREBUILT_RECOMP_LIB}")
    message(STATUS "Using CACHED libigi2_recomp.a: ${PREBUILT_RECOMP_LIB}")
    add_library(igi2_recomp STATIC IMPORTED)
    set_target_properties(igi2_recomp PROPERTIES IMPORTED_LOCATION "${PREBUILT_RECOMP_LIB}")
elseif(RECOMP_GENERATED_C)
    message(STATUS "Building libigi2_recomp.a from source (-Os)...")
    add_library(igi2_recomp STATIC ${RECOMP_GENERATED_C})
    target_compile_options(igi2_recomp PRIVATE
        -Os
        -mcpu=cell
        -ffunction-sections
        -fdata-sections
        -fno-inline-functions
        -fno-unroll-loops
        -fno-asynchronous-unwind-tables
        -fomit-frame-pointer
        -w
    )
endif()

# 2) Handwritten PS3 Runtime, Shims & Hot Native Code: MAX SPEED (-O3 -maltivec)
file(GLOB NATIVE_SRCS
    "${CMAKE_SOURCE_DIR}/runtime/src/*.c"
    "${CMAKE_SOURCE_DIR}/shim/src/*.c"
    "${CMAKE_SOURCE_DIR}/platform/ps3/*.c"
)

add_executable(igi2.elf ${NATIVE_SRCS})
target_compile_options(igi2.elf PRIVATE
    -O3
    -mcpu=cell
    -maltivec
    -mabi=altivec
    -ffast-math
    -funroll-loops
    -ffunction-sections
    -fdata-sections
    -fno-asynchronous-unwind-tables
    -Wall
)

if(TARGET igi2_recomp)
    target_link_libraries(igi2.elf PRIVATE igi2_recomp)
endif()

target_link_libraries(igi2.elf PRIVATE
    rsx gcm_sys sysutil sysmodule io audio m
)

target_link_options(igi2.elf PRIVATE
    -Wl,--gc-sections
    -Wl,--strip-all
    -Wl,-Map=${CMAKE_BINARY_DIR}/igi2_ps3.map
)
