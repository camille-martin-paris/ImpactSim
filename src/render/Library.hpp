// SPDX-License-Identifier: Apache-2.0
// What is needed of the system to load a library at run time, without <windows.h>.
#pragma once
#if defined(_WIN32)
extern "C" {
__declspec(dllimport) void* __stdcall LoadLibraryA(const char* name);
__declspec(dllimport) void* __stdcall GetProcAddress(void* library, const char* name);
}
#else
#include <dlfcn.h>
#endif
