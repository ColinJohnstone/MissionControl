#pragma once
/* Just enough of libstratosphere to run the Switch 2 connection logic on a PC. Time is simulated. */
#include <switch.h>
#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
namespace sim { inline long long now_ms = 900; void Step(); }
namespace ams {
    class Result { u32 v; public: constexpr Result(u32 r = 0) : v(r) { } constexpr u32 GetValue() const { return v; } };
    constexpr Result ResultSuccess() { return 0; }
    #define R_FAILED_(r) (::ams::Result(r).GetValue() != 0)
    #undef R_FAILED
    #undef R_SUCCEEDED
    #define R_FAILED(r) R_FAILED_(r)
    #define R_SUCCEEDED(r) (!R_FAILED_(r))
    #define R_TRY(x) do { const ::ams::Result _r = (x); if (R_FAILED(_r)) return _r; } while (0)
    #define R_RETURN(x) return (x)
    #define R_SUCCEED() return ::ams::ResultSuccess()
    template<class F> struct Exit { F f; ~Exit() { f(); } }; struct Tag { template<class F> Exit<F> operator+(F f) { return { f }; } };
    #define ON_RESULT_FAILURE if (false)
    struct TimeSpan { long long ms; long long GetMilliSeconds() const { return ms; } long long GetMicroSeconds() const { return ms * 1000; } static TimeSpan FromMilliSeconds(long long m) { return { m }; } };
    namespace os {
        constexpr size_t ThreadStackAlignment = 0x1000, MemoryPageSize = 0x1000;
        struct SdkMutex { constexpr SdkMutex() { } void lock() { } void unlock() { } };
        struct ThreadType { };
        enum EventClearMode { EventClearMode_AutoClear };
        struct Event { Event(EventClearMode) { } void Signal() { } void Clear() { } bool TimedWait(TimeSpan t) { if (t.ms > 100) return false; sim::Step(); return true; } };
        struct Tick { TimeSpan ToTimeSpan() const { return { sim::now_ms }; } }; inline Tick GetSystemTick() { return {}; }
        inline void GenerateRandomBytes(void *p, size_t n) { std::memset(p, 0x5a, n); }
        inline void (*g_entry)(void *) = nullptr;
        inline Result CreateThread(ThreadType *, void (*f)(void *), void *, void *, size_t, int) { g_entry = f; return 0; }
        inline void SetThreadNamePointer(ThreadType *, const char *) { } inline void StartThread(ThreadType *) { }
    }
    namespace hos { constexpr u32 Version_13_0_0 = 13u << 24; enum Version : u32 { Version_9_0_0 = 9u << 24, Version_12_0_0 = 12u << 24 }; inline u32 GetVersion() { return (20u << 24) | (1u << 16); } }
    namespace util { template<class T, size_t N> constexpr size_t size(T (&)[N]) { return N; } }
}
