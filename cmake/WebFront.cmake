# SPDX-License-Identifier: Apache-2.0
# WebFront serves the interface and opens its window: a header-only library, pinned to a commit. It detects the window engine
# of the platform (WebView2 on Windows, WKWebView on macOS, WebKitGTK 6.0 on Linux); without one, the interface opens in the
# browser of the system. -DFETCHCONTENT_SOURCE_DIR_WEBFRONT=/path builds
# against a local checkout.
include_guard(GLOBAL)
include(FetchContent)
set(IMPACTSIM_WEBFRONT_COMMIT 08f802706b0d160e755ec82bb0d541ba55b66656 CACHE STRING "Commit of WebFront")
set(WEBFRONT_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(WEBFRONT_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(WebFront
    GIT_REPOSITORY https://github.com/BareNative/WebFront.git
    GIT_TAG ${IMPACTSIM_WEBFRONT_COMMIT}
    EXCLUDE_FROM_ALL
    SYSTEM)
FetchContent_MakeAvailable(WebFront)
