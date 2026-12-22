# SPDX-License-Identifier: Apache-2.0
impactsim_module_library(impactsim_core
    MODULES core/Core.cppm core/Math.cppm core/Signal.cppm core/Image.cppm
    SOURCES core/Signal.cpp core/Image.cpp)
target_link_libraries(impactsim_core PUBLIC Threads::Threads)
