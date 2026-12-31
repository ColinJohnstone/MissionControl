#pragma once
/* Just enough of libstratosphere to run MissionControl's own controller code on a PC. Files are kept in memory. */
#include <switch.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <numeric>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#undef R_SUCCEEDED
#undef R_FAILED
#undef ALWAYS_INLINE
#undef PACKED
#undef NORETURN
#undef R_MODULE
#undef R_DESCRIPTION
#undef R_VALUE
#define ALWAYS_INLINE inline __attribute__((always_inline))
#define PACKED __attribute__((packed))
#define BITSIZEOF(x) (sizeof(x) * 8)
#define AMS_UNUSED(...) [&](auto &&...) { }(__VA_ARGS__)
#define AMS_ASSERT(x) do { if (!(x)) __builtin_trap(); } while (0)
#define AMS_ABORT_UNLESS(x) AMS_ASSERT(x)
#define AMS_UNREACHABLE_DEFAULT_CASE() default: __builtin_trap()
#define R_SUCCEEDED(r) (::ams::Result(r).GetValue() == 0)
#define R_FAILED(r) (!R_SUCCEEDED(r))
#define R_TRY(x) do { const ::ams::Result _r = (x); if (R_FAILED(_r)) return _r; } while (0)
#define R_RETURN(x) return (x)
#define R_SUCCEED() return ::ams::Result(0)
#define R_DISCARD(x) static_cast<void>(x)
#define R_UNLESS(c, r) do { if (!(c)) return (r); } while (0)
#define ON_SCOPE_EXIT const auto _exit = ::ams::Tag{} + [&]()
namespace sim { inline long long now_ns = 1'000'000'000; inline std::map<std::string, std::vector<uint8_t>> files; inline bool no_card = false; }
namespace ams {
    class Result { u32 v; public: constexpr Result(u32 r = 0) : v(r) { } constexpr u32 GetValue() const { return v; } constexpr bool IsFailure() const { return v != 0; } };
    template<class F> struct Exit { F f; ~Exit() { f(); } }; struct Tag { template<class F> Exit<F> operator+(F f) { return { f }; } };
    struct TimeSpan { s64 ns; s64 GetNanoSeconds() const { return ns; } s64 GetMicroSeconds() const { return ns / 1'000; } s64 GetMilliSeconds() const { return ns / 1'000'000; } static TimeSpan FromMilliSeconds(s64 m) { return { m * 1'000'000 }; } };
    namespace svc { inline Result ResultInvalidSize() { return 0xca01; } }
    namespace os {
        struct SdkMutex { constexpr SdkMutex() { } void lock() { } void unlock() { } };
        struct Tick { s64 t = 0; TimeSpan ToTimeSpan() const { return { t }; } Tick operator-(Tick o) const { return { t - o.t }; } }; inline Tick GetSystemTick() { return { sim::now_ns }; } inline TimeSpan ConvertToTimeSpan(Tick t) { return { t.t }; }
        enum EventClearMode { EventClearMode_AutoClear }; struct EventType { }; inline void InitializeEvent(EventType *, bool, EventClearMode) { } inline void FinalizeEvent(EventType *) { } inline void SignalEvent(EventType *) { } inline void WaitEvent(EventType *) { } inline bool TryWaitEvent(EventType *) { return false; } inline bool TimedWaitEvent(EventType *, TimeSpan) { return false; }
        struct SharedMemory; struct SystemEvent; using NativeHandle = Handle;
    }
    namespace hos { enum Version : u32 { Version_7_0_0 = 7u << 24, Version_9_0_0 = 9u << 24, Version_13_0_0 = 13u << 24 }; inline u32 GetVersion() { return 21u << 24; } }
    namespace fs {
        struct FileHandle { void *handle; }; enum { OpenMode_Write = 2, OpenMode_ReadWrite = 3 }; struct WriteOption { static constexpr int None = 0, Flush = 1; };
        inline int g_open = 0; using File = std::vector<uint8_t>;
        inline Result EnsureDirectory(const char *) { return sim::no_card ? 0x202 : 0; } inline Result HasFile(bool *o, const char *p) { *o = sim::files.count(p); return 0; }
        inline Result CreateFile(const char *p, s64 n) { sim::files[p].resize(n); return 0; } inline Result OpenFile(FileHandle *o, const char *p, int) { o->handle = &sim::files[p]; ++g_open; return 0; }
        inline void CloseFile(FileHandle f) { if (!f.handle) __builtin_trap(); --g_open; } inline Result FlushFile(FileHandle) { return 0; }
        inline Result ReadFile(FileHandle f, s64 at, void *d, size_t n) { auto &v = *static_cast<File *>(f.handle); if (at + n > v.size()) return 0x202; std::memcpy(d, v.data() + at, n); return 0; }
        inline Result WriteFile(FileHandle f, s64 at, const void *d, size_t n, int) { auto &v = *static_cast<File *>(f.handle); if (at + n > v.size()) return 0x202; std::memcpy(v.data() + at, d, n); return 0; }
    }
    namespace util {
        template<class T, size_t N> constexpr size_t size(T (&)[N]) { return N; }
        template<class... A> int SNPrintf(char *d, size_t n, const char *f, A... a) { return std::snprintf(d, n, f, a...); }
        template<class T> concept is_pod_c = std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T>; template<class T> struct is_pod { static constexpr bool value = is_pod_c<T>; };
    }
}
#include "util_bitpack.inc"
