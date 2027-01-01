cmake_minimum_required(VERSION 3.21)
project(GpsArrows CXX)

# A VISE plugin (https://github.com/letilav0/VISE): plugins\GpsArrows.asi beside vise_core.dll. It needs nothing
# but VISE's C ABI header (sdk/vise.h, from the VISE 0.5.0 SDK, ABI 1.5) and ViceHook's native wrappers
# (sdk/natives.h, nativecaller.h, types.h); sdk/main.h maps those wrappers onto VISE (src/vise_host.cpp).

set(GPSARROWS_VERSION "dev" CACHE STRING "Version written to vise.log at load (CI passes the release tag)")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")  # static runtime: no VC++ DLLs needed

add_library(GpsArrows SHARED src/gpsarrows.cpp src/vise_host.cpp src/update_check.cpp)
target_link_libraries(GpsArrows PRIVATE winhttp)  # the update check
target_include_directories(GpsArrows PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/sdk)
set_target_properties(GpsArrows PROPERTIES PREFIX "" SUFFIX ".asi")
target_compile_options(GpsArrows PRIVATE /W4 /bigobj /utf-8 /EHsc)
target_compile_definitions(GpsArrows PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN
                           GPSARROWS_VERSION="${GPSARROWS_VERSION}")
