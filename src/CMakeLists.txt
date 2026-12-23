# SPDX-License-Identifier: Apache-2.0
impactsim_module_library(impactsim_core
    MODULES core/Core.cppm core/Math.cppm core/Signal.cppm core/Image.cppm
    SOURCES core/Signal.cpp core/Image.cpp)
target_link_libraries(impactsim_core PUBLIC Threads::Threads)

impactsim_module_library(impactsim_model
    MODULES model/Model.cppm
    SOURCES model/Mesh.cpp model/Vehicle.cpp model/Scene.cpp)
target_link_libraries(impactsim_model PUBLIC impactsim_core)

impactsim_module_library(impactsim_physics
    MODULES physics/Physics.cppm physics/Api.cppm physics/Internal.cppm
    SOURCES physics/Explicit.cpp physics/FiniteElement.cpp physics/MassSpring.cpp physics/PositionBased.cpp
            physics/LumpedParameter.cpp physics/Simulation.cpp)
target_link_libraries(impactsim_physics PUBLIC impactsim_model impactsim_core)

impactsim_module_library(impactsim_occupant MODULES occupant/Occupant.cppm SOURCES occupant/Occupant.cpp)
target_link_libraries(impactsim_occupant PUBLIC impactsim_physics impactsim_model impactsim_core)

include("${PROJECT_SOURCE_DIR}/cmake/Vulkan.cmake")
impactsim_module_library(impactsim_render MODULES render/Render.cppm SOURCES render/Vulkan.cpp)
target_link_libraries(impactsim_render PUBLIC impactsim_occupant impactsim_physics impactsim_model impactsim_core PRIVATE impactsim_vulkan_headers)

add_executable(impactsim app/Main.cpp)
set_target_properties(impactsim PROPERTIES CXX_SCAN_FOR_MODULES ON CXX_MODULE_STD ON)
target_link_libraries(impactsim PRIVATE impactsim_render impactsim_occupant impactsim_physics impactsim_model impactsim_core impactsim_warnings)
