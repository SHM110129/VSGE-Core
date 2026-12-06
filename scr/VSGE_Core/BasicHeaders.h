#pragma once
#pragma warning(push, 0)
#pragma warning(disable: 4711, 4710)
#define _CRT_SECURE_NO_WARNINGS
#if defined(_OPENMP)
#include <omp.h>
#endif
#include <unordered_map>
#include <optional>
#include <queue>
#include <dwmapi.h>
#include <numeric>
#include <iostream>
#include <shobjidl.h> 
#include <thread>
#include <future>
#include <mutex>
#include <chrono>
#include <windows.h>
#include <atomic>
#include <cstdint>
#include <any>
#include <string>
#include <windowsx.h>
#include <format>
#include <commctrl.h>
#include <functional>
#include <fstream>
#include <shlwapi.h>
#include <cmath>
#include <cassert>
#include <bitset>
#include <vector>
#include <algorithm>
#include <map>
#include <utility>
#include <uxtheme.h>
#include <vssym32.h>
#include <typeinfo>
#include <typeindex>
#include <set>
#include <sstream>
#include <concepts>
#include <filesystem>
#include <array>
#include <random>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <wrl/client.h>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <stdexcept>
#include <string_view>
#include <cstddef>
#include <type_traits>
#include <propidl.h>
#include <stdlib.h>
#include <string.h>
#include <codecapi.h>
#include <stdarg.h>
#include <propsys.h>
#include <psapi.h>
#include <shellapi.h>
#include <emmintrin.h>
#include <immintrin.h>
#define CL_TARGET_OPENCL_VERSION 200

#if defined(__has_include)
#if __has_include(<CL/cl.h>)
#include <CL/cl.h>
#define OPENCL_INCLUDED
#elif __has_include(<OpenCL/cl.h>)
#include <OpenCL/cl.h>
#define OPENCL_INCLUDED
#endif
#elif defined(OPENCL_INCLUDED)
#include <CL/cl.h>
#endif

#pragma comment(linker,"\"/manifestdependency:type='win32'name='Microsoft.Windows.Common-Controls' version='6.0.0.0'processorArchitecture='*' publicKeyToken='6595b64144ccf1df' language='*'\"")
#pragma comment(lib, "user32.lib")
#pragma comment(lib, "gdi32.lib")
#pragma comment(lib, "shell32.lib")
#pragma comment(lib, "shlwapi.lib")
#pragma comment(lib, "comctl32.lib")
#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "dwmapi.lib")
#pragma comment(lib, "uxtheme.lib")
#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "strmiids.lib")
#pragma comment(lib, "mfreadwrite.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "propsys.lib")
#pragma comment(lib, "shell32.lib")
#undef max
#undef min
#pragma warning(pop)