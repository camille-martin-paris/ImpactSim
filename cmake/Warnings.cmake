# SPDX-License-Identifier: Apache-2.0
# Warnings of the project's own targets, as errors unless IMPACTSIM_WARNINGS_AS_ERRORS is OFF.
option(IMPACTSIM_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)

add_library(impactsim_warnings INTERFACE)
if(MSVC)
    target_compile_options(impactsim_warnings INTERFACE /W4 /permissive- /wd4996
        $<$<BOOL:${IMPACTSIM_WARNINGS_AS_ERRORS}>:/WX>)
else()
    target_compile_options(impactsim_warnings INTERFACE
        -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wnon-virtual-dtor -Wold-style-cast
        -Woverloaded-virtual -Wimplicit-fallthrough
        $<$<BOOL:${IMPACTSIM_WARNINGS_AS_ERRORS}>:-Werror>
        # GCC 16 mistakes the control block of a make_shared for another type once the std module is inlined.
        $<$<CXX_COMPILER_ID:GNU>:-Wno-error=array-bounds -Wno-error=stringop-overflow>)
endif()

# impactsim_module_library(<name> MODULES <interfaces...> SOURCES <implementation units...>)
# A static library made of C++ modules that import std.
function(impactsim_module_library name)
    cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "MODULES;SOURCES")
    add_library(${name} STATIC)
    target_sources(${name}
        PUBLIC FILE_SET CXX_MODULES BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR} FILES ${arg_MODULES}
        PRIVATE ${arg_SOURCES})
    set_target_properties(${name} PROPERTIES CXX_SCAN_FOR_MODULES ON CXX_MODULE_STD ON)
    target_compile_features(${name} PUBLIC cxx_std_23)
    target_link_libraries(${name} PRIVATE $<BUILD_INTERFACE:impactsim_warnings>)
endfunction()
