/* Tests that what a game asks of the motors arrives at the controller unchanged and in time. */
#include "switch2_vibration.hpp"
#include <cstdio>
#include <vector>
using namespace ams::switch2; using namespace ams::switch2::vibration; using protocol::ProductIdProController2;
static int g_failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); ++g_failures; } } while (0)

/* A tap as recorded from a Switch 2: strength and pitch of the low and high band. */
constexpr int Tap[][4] = { { 6, 415, 2, 478 }, { 20, 406, 24, 499 }, { 51, 409, 34, 469 }, { 64, 391, 26, 463 }, { 43, 379, 11, 451 }, { 34, 373, 2, 451 }, { 12, 355, 2, 478 }, { 7, 355, 2, 478 }, { 51, 409, 32, 466 }, { 65, 391, 28, 466 }, { 45, 379, 16, 463 }, { 36, 373, 2, 451 } };
constexpr int Length = sizeof(Tap) / sizeof(Tap[0]);
static Vibration Make(const int *t) { const auto a = [](int v) { return uint16_t((v * 0xffff + 1022) / 1023); }; return { a(t[0]), a(t[2]), uint16_t(t[1]), uint16_t(t[3]) }; }

constexpr Mode Together = { "", 8, 2, 5, 3, false }, Single = { "", 4, 1, 0, 1, false }, Merged = { "", 8, 1, 0, 1, true }, Many = { "", 12, 3, 11, 3, false };
struct Played { int64_t ms; int low, low_pitch, high, high_pitch; };

/* The game sets a new value every step, our loop runs every few milliseconds. Returns what the controller is told, without repetitions. */
static std::vector<Played> Run(const Mode &mode, int step, int loop, int *packets, int64_t *latency) {
    Queue left, right; Sender sender; std::vector<Played> out; *packets = 0; *latency = 0; int sent = 0;
    for (int64_t now = 10'000; now < 10'600; ++now) {
        const int64_t t = now - 10'000; if (t % step == 0) { const int i = t / step; const Vibration v = i < Length ? Make(Tap[i]) : Vibration{}; left.Push(v, now); right.Push(v, now); }
        Packet p; if (t % loop != 0 || !sender.GetNext(&p, &left, &right, mode, now)) continue;
        uint8_t b[protocol::VibrationReportSize]; protocol::BuildVibrationReport(b, ProductIdProController2, (*packets)++, p.left, p.right, p.count);
        CHECK((b[1] >> 4) == int(4 + p.count) && b[1] == b[0x11] && std::equal(b + 1, b + 0x11, b + 0x11));
        for (size_t i = 0; i < p.count; ++i) { uint64_t v = 0; for (int k = 4; k >= 0; --k) v = v << 8 | b[2 + 5 * i + k]; const Played q = { now, int(v >> 10 & 0x3ff), int(v & 0x3ff), int(v >> 30 & 0x3ff), int(v >> 20 & 0x3ff) };
            if (!out.empty() && out.back().low == q.low && out.back().low_pitch == q.low_pitch && out.back().high == q.high) { continue; }
            out.push_back(q); if (sent < Length) *latency = std::max(*latency, now - (10'000 + int64_t(sent++) * step)); }
    }
    CHECK(!sender.IsActive()); return out;
}
static bool IsExact(const std::vector<Played> &p) { if (p.size() != Length + 1u) return false; for (int i = 0; i < Length; ++i) if (p[i].low != Tap[i][0] || p[i].low_pitch != Tap[i][1] || p[i].high != Tap[i][2] || p[i].high_pitch != Tap[i][3]) return false; return p.back().low == 0 && p.back().high == 0; }

int main() {
    int packets; int64_t latency;
    for (const int step : { 4, 5, 8, 16 }) for (const int loop : { 1, 3, 4 }) {
        CHECK(IsExact(Run(Together, step, loop, &packets, &latency)) && latency <= 14); if (step == 5) CHECK(packets <= 12);
        CHECK(IsExact(Run(Many, step, loop, &packets, &latency)) && latency <= 18);
        if (step >= 5 || loop != 3) CHECK(IsExact(Run(Single, step, loop, &packets, &latency)) && latency <= 14);
    }
    const auto merged = Run(Merged, 5, 1, &packets, &latency); CHECK(!IsExact(merged) && merged.size() < Length + 1u); std::printf("a tap of %d steps arrives as %zu when merged, as in build 12\n", Length, merged.size() - 1);

    /* Held for long: repeated, then switched off when the game is gone. */
    { Queue q; Sender s; Packet p; int n = 0; int64_t last = 0; q.Push({ 1000, 0 }, 5'000); for (int64_t t = 5'000; t < 12'000; ++t) if (s.GetNext(&p, &q, nullptr, Together, t)) { ++n; last = t; CHECK(p.count == 1 && p.right[0].low == 0); } CHECK(n > 350 && n < 400 && last < 8'050); }
    /* Nobody took it at the time, so it's no longer wanted. Endless silence isn't sent. */
    { Queue q; Sender s; Packet p; for (int i = 0; i < 20; ++i) q.Push({ uint16_t(i + 1), 0 }, 5'000 + i); q.Push({}, 5'020); CHECK(!s.GetNext(&p, &q, nullptr, Together, 6'000) && q.GetMerged() == 0); for (int i = 0; i < 100; ++i) q.Push({}, 6'000 + i); CHECK(q.GetCount() == 0); }
    /* Too much to send: short pulses still come through. */
    { Queue q; Packet p; Sender s; bool seen = false; for (int64_t t = 5'000; t < 5'500; ++t) { q.Push({ uint16_t(t == 5'250 ? 0xffff : 100), 0 }, t); if (s.GetNext(&p, &q, nullptr, Together, t)) for (size_t i = 0; i < p.count; ++i) seen = seen || p.left[i].low == 0xffff; } CHECK(seen && q.GetMerged() > 0 && q.GetCount() <= 6); }
    std::printf(g_failures ? "%d FAILURES\n" : "all vibration tests passed\n", g_failures); return g_failures != 0;
}
