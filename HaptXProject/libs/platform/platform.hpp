#pragma once
// Windows headers, in the one order that compiles: winsock2.h before windows.h,
// and no min/max macros (they break std::min / std::max). Every lib that needs
// Windows or the HaptX SDK includes this first.

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#pragma comment(lib, "ws2_32.lib")
#endif
