// As much of a made-up Windows as the plugin uses, for test_plugin.cpp: no file can be opened, and no fault is caught.
#pragma once
#include <bits/stdc++.h>  // (all of it before __try gets its other meaning: these headers have one of their own)
#include <x86intrin.h>

#pragma clang diagnostic ignored "-Wformat"  // (there a DWORD is an unsigned long)

#define __declspec(x)
#define WINAPI
#define APIENTRY
using BYTE = uint8_t;
using WORD = uint16_t;
using SHORT = int16_t;
using DWORD = uint32_t;
using LONG = int32_t;
using BOOL = int;
using LPVOID = void*;
using LPCVOID = const void*;
using LPDWORD = DWORD*;
using HANDLE = void*;
using HMODULE = void*;
using HINSTANCE = void*;
using HWND = void*;
using FARPROC = void (*)();
union LARGE_INTEGER { int64_t QuadPart; };
struct SYSTEMTIME { WORD wYear, wMonth, wDayOfWeek, wDay, wHour, wMinute, wSecond, wMilliseconds; };
struct FILETIME { DWORD dwLowDateTime, dwHighDateTime; };
struct RECT { LONG left, top, right, bottom; };
using LPRECT = RECT*;
struct MEMORY_BASIC_INFORMATION { void *BaseAddress, *AllocationBase; DWORD AllocationProtect; size_t RegionSize; DWORD State, Protect, Type; };

constexpr BOOL TRUE = 1, FALSE = 0;
constexpr DWORD MEM_COMMIT = 0x1000, PAGE_READONLY = 0x02, PAGE_READWRITE = 0x04, PAGE_WRITECOPY = 0x08, PAGE_EXECUTE_READ = 0x20,
                PAGE_EXECUTE_READWRITE = 0x40, PAGE_EXECUTE_WRITECOPY = 0x80, PAGE_GUARD = 0x100;
constexpr DWORD INVALID_FILE_ATTRIBUTES = ~0u, FILE_ATTRIBUTE_DIRECTORY = 0x10, FILE_ATTRIBUTE_NORMAL = 0x80, ERROR_FILE_NOT_FOUND = 2,
                ERROR_PATH_NOT_FOUND = 3, GENERIC_WRITE = 0x40000000, FILE_SHARE_READ = 1, CREATE_NEW = 1, MOVEFILE_REPLACE_EXISTING = 1,
                MOVEFILE_WRITE_THROUGH = 8, DLL_PROCESS_DETACH = 0, DLL_PROCESS_ATTACH = 1;
constexpr unsigned CP_UTF8 = 65001;
constexpr int EXCEPTION_EXECUTE_HANDLER = 1;
constexpr DWORD EXCEPTION_ACCESS_VIOLATION = 0xC0000005;
#define INVALID_HANDLE_VALUE (reinterpret_cast<HANDLE>(intptr_t(-1)))
#undef __try
#define __try if (true)
#define __except(...) else if ((__VA_ARGS__))
#define GetExceptionCode() 0u

// the test's
size_t VirtualQuery(LPCVOID at, MEMORY_BASIC_INFORMATION* to, size_t size);
BOOL QueryPerformanceCounter(LARGE_INTEGER* to);  // in microseconds

inline BOOL QueryPerformanceFrequency(LARGE_INTEGER* to) { return to->QuadPart = 1000000, TRUE; }
inline void GetSystemTime(SYSTEMTIME* to) { *to = {}; }
inline void GetSystemTimeAsFileTime(FILETIME* to) { *to = {}; }
inline DWORD GetCurrentProcessId() { return 1; }
inline HMODULE GetModuleHandleW(const wchar_t*) { return nullptr; }
inline FARPROC GetProcAddress(HMODULE, const char*) { return nullptr; }
inline DWORD GetModuleFileNameW(HMODULE, wchar_t* to, DWORD room) { return DWORD(std::wcslen(std::wcsncpy(to, L"C:\\RouteArrows.asi", room))); }
inline DWORD GetLastError() { return ERROR_FILE_NOT_FOUND; }
inline DWORD GetFileAttributesW(const wchar_t*) { return INVALID_FILE_ATTRIBUTES; }
inline std::FILE* _wfopen(const wchar_t*, const wchar_t*) { return nullptr; }
inline BOOL MoveFileExW(const wchar_t*, const wchar_t*, DWORD) { return FALSE; }
inline BOOL DeleteFileW(const wchar_t*) { return FALSE; }
inline HANDLE CreateFileW(const wchar_t*, DWORD, DWORD, void*, DWORD, DWORD, HANDLE) { return INVALID_HANDLE_VALUE; }
inline BOOL WriteFile(HANDLE, const void*, DWORD, DWORD*, void*) { return FALSE; }
inline BOOL CloseHandle(HANDLE) { return TRUE; }
inline int WideCharToMultiByte(unsigned, DWORD, const wchar_t* from, int, char* to, int room, void*, void*) {
    return std::snprintf(to, size_t(room), "%ls", from) + 1;
}
