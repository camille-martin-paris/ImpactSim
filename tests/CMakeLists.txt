# SPDX-License-Identifier: Apache-2.0
impactsim_module_library(impactsim_testing MODULES Testing.cppm)

# impactsim_test(<name> <source> <libraries...>): one executable per suite, run by CTest.
function(impactsim_test name source)
    add_executable(${name} ${source})
    set_target_properties(${name} PROPERTIES CXX_SCAN_FOR_MODULES ON CXX_MODULE_STD ON)
    target_link_libraries(${name} PRIVATE impactsim_testing impactsim_warnings ${ARGN})
    add_test(NAME ${name} COMMAND ${name})
endfunction()

impactsim_test(core_tests CoreTests.cpp impactsim_core)
impactsim_test(model_tests ModelTests.cpp impactsim_model impactsim_core)
impactsim_test(physics_tests PhysicsTests.cpp impactsim_physics impactsim_model impactsim_core)
impactsim_test(occupant_tests OccupantTests.cpp impactsim_occupant impactsim_physics impactsim_model impactsim_core)
impactsim_test(render_tests RenderTests.cpp impactsim_render impactsim_occupant impactsim_physics impactsim_model impactsim_core)
impactsim_test(backend_tests BackendTests.cpp impactsim_backend)
