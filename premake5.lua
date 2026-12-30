workspace "igi2-ps3"
    configurations { "Debug", "Release" }
    platforms { "x86_64" }
    location "build-premake"

project "igi2_core_host"
    kind "StaticLib"
    language "C"
    cdialect "C11"
    targetdir "build-premake/bin/%{cfg.buildcfg}"
    objdir "build-premake/obj/%{cfg.buildcfg}"

    includedirs {
        "runtime/include"
    }

    files {
        "runtime/src/recomp_rt.c",
        "runtime/src/guest_mem.c",
        "shim/src/d3d8.c",
        "shim/src/dinput8.c",
        "shim/src/mss32.c",
        "shim/src/win32_stubs.c"
    }

    buildoptions { "-Wall", "-Wextra", "-Wno-format-truncation", "-Werror" }

    filter "configurations:Debug"
        defines { "DEBUG" }
        symbols "On"
        optimize "Off"

    filter "configurations:Release"
        defines { "NDEBUG" }
        optimize "Speed"
