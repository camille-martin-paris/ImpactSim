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

# The engine behind the interface, then the host of the interface: the only unit that includes WebFront, compiled without the
# modules. It sees the engine through app/Backend.hpp, a plain header.
impactsim_module_library(impactsim_backend SOURCES app/Backend.cpp)
target_link_libraries(impactsim_backend PUBLIC impactsim_render impactsim_occupant impactsim_physics impactsim_model impactsim_core)

include("${PROJECT_SOURCE_DIR}/cmake/WebFront.cmake")
add_library(impactsim_host STATIC app/Host.cpp)
set_target_properties(impactsim_host PROPERTIES CXX_SCAN_FOR_MODULES OFF)
target_compile_features(impactsim_host PUBLIC cxx_std_23)
target_link_libraries(impactsim_host PRIVATE WebFront::WebFront impactsim_backend)
webfront_use_native_window(impactsim_host)
webfront_embed_directory(impactsim_host "${PROJECT_SOURCE_DIR}/ui" CLASS AppUI NAMESPACE impactsim::ui EXCLUDE "(^|/)[.]")

add_executable(impactsim app/Main.cpp)
set_target_properties(impactsim PROPERTIES CXX_SCAN_FOR_MODULES ON CXX_MODULE_STD ON)
target_link_libraries(impactsim PRIVATE impactsim_host impactsim_backend impactsim_render impactsim_occupant impactsim_physics impactsim_model impactsim_core impactsim_warnings)
