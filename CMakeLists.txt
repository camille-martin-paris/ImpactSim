# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 4.2)

include("${CMAKE_CURRENT_LIST_DIR}/cmake/ImportStd.cmake")
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# An upstream LLVM on macOS, unlike the Clang of Xcode, does not know where the SDK is: without it neither the compiler
# nor its dependency scanner finds the headers of the system.
if(CMAKE_HOST_APPLE AND NOT CMAKE_OSX_SYSROOT AND NOT DEFINED ENV{SDKROOT})
    execute_process(COMMAND xcrun --show-sdk-path OUTPUT_VARIABLE impactsim_sdk OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(impactsim_sdk)
        set(CMAKE_OSX_SYSROOT "${impactsim_sdk}" CACHE PATH "The macOS SDK")
    endif()
endif()

project(ImpactSim
    VERSION 0.1.0
    DESCRIPTION "Vehicle crash simulation: explicit finite elements, mass-spring networks, crash-test dummies, Vulkan rendering"
    HOMEPAGE_URL "https://github.com/camille-martin-paris/ImpactSim"
    LANGUAGES CXX)

if(NOT CMAKE_GENERATOR MATCHES "Ninja|Visual Studio")
    message(FATAL_ERROR "C++ modules need the Ninja generator (or Visual Studio); this is ${CMAKE_GENERATOR}.")
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang")
    message(FATAL_ERROR "The Clang of Xcode has no `import std;`: use the LLVM of Homebrew (brew install llvm) with "
                        "-DCMAKE_CXX_COMPILER=$(brew --prefix llvm)/bin/clang++.")
elseif((CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "16.1")
        OR (CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "20")
        OR (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "19.40"))
    message(FATAL_ERROR "ImpactSim needs GCC 16.1, Clang 20 with libc++, or MSVC 19.40; this is "
                        "${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}.")
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND NOT MSVC)
    add_compile_options(-stdlib=libc++)
    add_link_options(-stdlib=libc++)
endif()
if(MSVC)
    # Sources are UTF-8, for every target and for the std module: MSVC refuses a module built with another character set.
    string(APPEND CMAKE_CXX_FLAGS " /utf-8")
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Cache)
include(Warnings)

find_package(Threads REQUIRED)

# The LLVM of Homebrew compiles against its own libc++ and would link against the older one of the system.
if(APPLE AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    file(REAL_PATH "${CMAKE_CXX_COMPILER}" _clang)
    get_filename_component(_clang "${_clang}" DIRECTORY)
    foreach(_libraries "${_clang}/../lib/c++" "${_clang}/../lib")
        cmake_path(NORMAL_PATH _libraries)
        if(EXISTS "${_libraries}/libc++.dylib")
            add_link_options("-L${_libraries}" "-Wl,-rpath,${_libraries}")
            break()
        endif()
    endforeach()
endif()

add_subdirectory(src)

include(CTest)
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
