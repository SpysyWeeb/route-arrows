// The Windows and ViceHook calls the plugin makes, answered by PengVIn's mod host and Linux: for route_arrows.cpp alone.
// A name here means what it means in Windows, as far as the plugin uses it. The game itself is the same Windows program,
// so its functions are called through WINAPI pointers, and its memory is described as VirtualQuery would.
#pragma once
#include "pengvin_mod.hpp"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <cwchar>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#define __declspec(x)
#define WINAPI __attribute__((ms_abi))
using BYTE = uint8_t;
using WORD = uint16_t;
using SHORT = int16_t;
using DWORD = uint32_t;
using LONG = int32_t;
using BOOL = int;
using LPCVOID = const void*;
using LPDWORD = DWORD*;
using HMODULE = void*;
using HWND = void*;
using FARPROC = void (*)();
union LARGE_INTEGER { int64_t QuadPart; };
struct SYSTEMTIME { WORD wYear, wMonth, wDay, wHour, wMinute, wSecond, wMilliseconds; };
struct RECT { LONG left, top, right, bottom; };
using LPRECT = RECT*;
struct MEMORY_BASIC_INFORMATION { void* BaseAddress; size_t RegionSize; DWORD State, Protect; };

constexpr BOOL TRUE = 1, FALSE = 0;
constexpr DWORD MEM_COMMIT = PENGVIN_MEM_COMMIT;
constexpr DWORD PAGE_READONLY = 0x02, PAGE_READWRITE = 0x04, PAGE_WRITECOPY = 0x08, PAGE_EXECUTE_READ = 0x20,
                PAGE_EXECUTE_READWRITE = 0x40, PAGE_EXECUTE_WRITECOPY = 0x80, PAGE_GUARD = 0x100;
constexpr DWORD INVALID_FILE_ATTRIBUTES = ~0u, FILE_ATTRIBUTE_DIRECTORY = 0x10, FILE_ATTRIBUTE_NORMAL = 0x80;
constexpr DWORD MOVEFILE_REPLACE_EXISTING = 1, MOVEFILE_WRITE_THROUGH = 8, EXCEPTION_ACCESS_VIOLATION = 0xC0000005;
constexpr DWORD ERROR_FILE_NOT_FOUND = ENOENT, ERROR_PATH_NOT_FOUND = ENOTDIR;  // GetLastError's codes are errno's here
constexpr unsigned CP_UTF8 = 65001;

// ---- time -----------------------------------------------------------------------------------------------------------
inline BOOL QueryPerformanceFrequency(LARGE_INTEGER* to) { return to->QuadPart = 1000000000, TRUE; }
inline BOOL QueryPerformanceCounter(LARGE_INTEGER* to) {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    to->QuadPart = int64_t(t.tv_sec) * 1000000000 + t.tv_nsec;
    return TRUE;
}
inline void GetSystemTime(SYSTEMTIME* to) {
    timespec t{};
    tm utc{};
    clock_gettime(CLOCK_REALTIME, &t);
    gmtime_r(&t.tv_sec, &utc);
    *to = {WORD(utc.tm_year + 1900), WORD(utc.tm_mon + 1), WORD(utc.tm_mday), WORD(utc.tm_hour), WORD(utc.tm_min), WORD(utc.tm_sec),
           WORD(t.tv_nsec / 1000000)};
}

// ---- text and files: a wchar_t holds a whole character here, and a path is UTF-8 --------------------------------------
inline std::string narrow(const wchar_t* text) {
    std::string out;
    for (; *text; ++text) {
        const uint32_t c = uint32_t(*text);
        if (c < 0x80) out += char(c);
        else if (c < 0x800) out += {char(0xC0 | c >> 6), char(0x80 | (c & 0x3F))};
        else if (c < 0x10000) out += {char(0xE0 | c >> 12), char(0x80 | (c >> 6 & 0x3F)), char(0x80 | (c & 0x3F))};
        else out += {char(0xF0 | (c >> 18 & 7)), char(0x80 | (c >> 12 & 0x3F)), char(0x80 | (c >> 6 & 0x3F)), char(0x80 | (c & 0x3F))};
    }
    return out;
}
// text's length once wide, which is written to `to` when it fits with its closing 0; 0 when it does not, or is no UTF-8.
inline DWORD widen(const std::string& text, wchar_t* to, DWORD room) {
    DWORD n = 0;
    for (size_t i = 0; i < text.size(); ++n) {
        const auto byte = [&](size_t at) { return at < text.size() ? uint32_t(uint8_t(text[at])) : 0u; };
        const uint32_t first = byte(i++);
        const int more = first < 0x80 ? 0 : first >= 0xF0 ? 3 : first >= 0xE0 ? 2 : first >= 0xC0 ? 1 : -1;
        uint32_t c = more <= 0 ? first : first & (0x3Fu >> more);
        for (int k = 0; k < more; ++k, c = c << 6 | (byte(i++) & 0x3F))
            if ((byte(i) & 0xC0) != 0x80) return 0;
        if (more < 0 || n + 1 >= room) return 0;
        to[n] = wchar_t(c);
    }
    to[n] = 0;
    return n;
}
inline int WideCharToMultiByte(unsigned, DWORD, const wchar_t* from, int, char* to, int room, void*, void*) {
    const std::string text = narrow(from);
    if (text.size() >= size_t(room)) return 0;
    std::memcpy(to, text.c_str(), text.size() + 1);
    return int(text.size()) + 1;
}
// module: none for the game's program; else the mod, whose settings and log lie in its folder.
inline DWORD GetModuleFileNameW(HMODULE module, wchar_t* to, DWORD room) {
    if (module) {
        const pengvin_utf8_t& folder = pengvin::host->mod_dir;
        return widen(std::string(reinterpret_cast<const char*>(folder.data), folder.len) + "/RouteArrows.so", to, room);
    }
    char path[4096];
    const ssize_t n = readlink("/proc/self/exe", path, sizeof path);
    return n > 0 ? widen(std::string(path, size_t(n)), to, room) : 0;
}
inline DWORD GetLastError() { return DWORD(errno); }
inline DWORD GetFileAttributesW(const wchar_t* path) {
    struct stat s{};
    if (stat(narrow(path).c_str(), &s) != 0) return INVALID_FILE_ATTRIBUTES;
    return S_ISDIR(s.st_mode) ? FILE_ATTRIBUTE_DIRECTORY : FILE_ATTRIBUTE_NORMAL;
}
inline std::FILE* _wfopen(const wchar_t* path, const wchar_t* mode) { return std::fopen(narrow(path).c_str(), narrow(mode).c_str()); }
inline BOOL MoveFileExW(const wchar_t* from, const wchar_t* to, DWORD) { return std::rename(narrow(from).c_str(), narrow(to).c_str()) == 0; }
inline BOOL DeleteFileW(const wchar_t* path) { return unlink(narrow(path).c_str()) == 0; }

// ---- the game's memory, and faults ------------------------------------------------------------------------------------
inline size_t VirtualQuery(LPCVOID at, MEMORY_BASIC_INFORMATION* to, size_t size) {
    pengvin_memory_region_t r{};
    r.size = sizeof r;
    const pengvin_regions_api_t& regions = pengvin::host->regions;
    if (!regions.query(regions.ctx, reinterpret_cast<uintptr_t>(at), &r)) return 0;
    *to = {reinterpret_cast<void*>(r.base), size_t(r.region_size), r.state, r.protect};
    return size;
}
// fn(arg) under the host's guard: 0, or after a fault its code, EXCEPTION_ACCESS_VIOLATION for one of memory and the
// signal's number for any other. What was on the stack is dropped without being unwound, as __except does it.
inline unsigned hostGuarded(void (*fn)(void*), void* arg) {
    struct Call { void (*fn)(void*); void* arg; } call{fn, arg};
    uint32_t signal = 0;
    uintptr_t at = 0;
    const pengvin_memory_ext_api_t& memory = pengvin::host->memory_ext;
    const auto run = [](uintptr_t c) { reinterpret_cast<Call*>(c)->fn(reinterpret_cast<Call*>(c)->arg); };
    if (memory.run_guarded(memory.ctx, run, reinterpret_cast<uintptr_t>(&call), &signal, &at)) return 0;
    return signal == 11 || signal == 7 ? EXCEPTION_ACCESS_VIOLATION : signal ? signal : 1;
}

// ---- what the plugin looks up by name -----------------------------------------------------------------------------------
inline std::atomic<int> g_viewW{0}, g_viewH{0};  // the picture's size in pixels, as last drawn on
// The first pad that is connected: its slot, or -1.
inline int padSlot(pengvin_pad_t* pad) {
    for (uint32_t slot = 0; slot < 8; ++slot)
        if (pengvin::host->input.pad_state(slot, pad)) return int(slot);
    return -1;
}
FARPROC GetProcAddress(HMODULE, const char* name);
inline HMODULE GetModuleHandleW(const wchar_t*) { return &g_viewW; }  // any but none: GetProcAddress goes by the name alone
inline DWORD GetCurrentProcessId() { return 1; }
