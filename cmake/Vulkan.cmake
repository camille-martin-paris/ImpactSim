# SPDX-License-Identifier: Apache-2.0
# The Vulkan headers, and nothing else of Vulkan: ImpactSim loads the Vulkan library of the system when it runs, so
# building it needs neither an SDK nor a driver. Headers already installed are used; otherwise the release pinned here is
# downloaded.
include_guard(GLOBAL)

add_library(impactsim_vulkan_headers INTERFACE)
find_package(VulkanHeaders CONFIG QUIET)
if(TARGET Vulkan::Headers)
    target_link_libraries(impactsim_vulkan_headers INTERFACE Vulkan::Headers)
else()
    include(FetchContent)
    FetchContent_Declare(impactsim_vulkan_headers_source
        URL https://github.com/KhronosGroup/Vulkan-Headers/archive/refs/tags/v1.4.309.tar.gz
        URL_HASH SHA256=437925ada160d86ed763d29dcb9318c1bb0d024d7deaf77bc7c170b8eb6b6f10
        SOURCE_SUBDIR do-not-configure  # only the headers are wanted
    )
    FetchContent_MakeAvailable(impactsim_vulkan_headers_source)
    target_include_directories(impactsim_vulkan_headers SYSTEM INTERFACE "${impactsim_vulkan_headers_source_SOURCE_DIR}/include")
endif()
target_compile_definitions(impactsim_vulkan_headers INTERFACE VK_NO_PROTOTYPES)
if(CMAKE_DL_LIBS)
    target_link_libraries(impactsim_vulkan_headers INTERFACE ${CMAKE_DL_LIBS})
endif()
