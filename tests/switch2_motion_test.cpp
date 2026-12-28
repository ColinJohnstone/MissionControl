/* Tests for the motion sensors and for the copy of the hid service's memory that games are given. */
#include "hid_shared_memory_copy.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <thread>
using namespace ams; using namespace ams::switch2; using mitm::hid::Sensor;
static int g_failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); ++g_failures; } } while (0)

static float Down(const motion::Sample &s, const float a[3]) {  /* angle in degrees between gravity and what the orientation says about it */
    float dot = 0, l = 0; for (int i = 0; i < 3; ++i) { dot += -s.direction[i][2] * a[i]; l += a[i] * a[i]; } return std::acos(std::min(1.0f, std::max(-1.0f, dot / std::sqrt(l)))) * 57.29578f;
}
static bool IsRotation(const motion::Sample &s) {
    const auto &d = s.direction; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) { float v = 0; for (int k = 0; k < 3; ++k) v += d[i][k] * d[j][k]; if (std::abs(v - (i == j)) > 1e-3f) return false; }
    return std::abs(d[0][0] * (d[1][1] * d[2][2] - d[1][2] * d[2][1]) - d[0][1] * (d[1][0] * d[2][2] - d[1][2] * d[2][0]) + d[0][2] * (d[1][0] * d[2][1] - d[1][1] * d[2][0]) - 1) < 1e-3f;
}

static void TestTracker() {
    constexpr float Raw = 32767.0f / 2000.0f;   /* per degree per second */
    std::mt19937 rng(1); std::normal_distribution<float> noise(0, 4);
    const auto n = [&](float v) { return int16_t(std::lround(v + noise(rng))); };
    motion::Sample s;
    { /* lying flat, then a quarter turn to the left as seen from above */
        motion::Tracker t; for (int i = 0; i < 400; ++i) { const int16_t a[3] = { 0, 0, 4096 }, g[3] = { n(-20), n(-5), n(10) }; s = t.Update(a, g, 5000); }
        CHECK(std::abs(s.acceleration[2] + 1) < 0.01f && IsRotation(s) && std::abs(s.direction[0][0] - 1) < 0.01f && std::abs(t.GetBias()[0] + 20) < 2);
        const float before = s.angle[2]; for (int i = 0; i < 200; ++i) { const int16_t a[3] = { 0, 0, 4096 }, g[3] = { n(-20), n(-5), n(10 + 90 * Raw) }; s = t.Update(a, g, 5000); }
        CHECK(std::abs(s.angle[2] - before - 0.25f) < 0.003f && std::abs(s.angular_velocity[2] - 0.25f) < 0.005f);
        CHECK(std::abs(s.direction[0][1] - 1) < 0.02f && std::abs(s.direction[1][0] + 1) < 0.02f && IsRotation(s));   /* its right side now points away from the player, its front to the left */
    }
    { /* top edge raised by 60 degrees: turning about x, gravity moves towards the bottom edge */
        motion::Tracker t; float angle = 0; for (int i = 0; i < 600; ++i) { const bool turning = i >= 300 && i < 500; angle += turning ? 60 * 0.005f : 0; const float r = angle / 57.29578f;
            const int16_t a[3] = { 0, int16_t(4096 * std::sin(r)), int16_t(4096 * std::cos(r)) }, g[3] = { n(turning ? 60 * Raw : 0), n(0), n(0) }; s = t.Update(a, g, 5000); if (i > 0) CHECK(Down(s, s.acceleration) < 1.0f); }
        CHECK(std::abs(s.direction[1][2] - std::sin(60 / 57.29578f)) < 0.02f && std::abs(s.acceleration[1] + 0.866f) < 0.01f);
    }
    { /* the wrong idea of zero at first, as when picked up while slowly turning */
        motion::Tracker t; const int16_t a[3] = { 0, 0, 4096 }; for (int i = 0; i < 100; ++i) { const int16_t g[3] = { n(0), n(0), n(80) }; t.Update(a, g, 5000); }
        CHECK(std::abs(t.GetBias()[2] - 80) < 3); for (int i = 0; i < 4000; ++i) { const int16_t g[3] = { n(0), n(0), n(0) }; s = t.Update(a, g, 5000); }
        const float before = s.angle[2]; for (int i = 0; i < 2000; ++i) { const int16_t g[3] = { n(0), n(0), n(0) }; s = t.Update(a, g, 5000); } CHECK(std::abs(s.angle[2] - before) * 360 < 0.5f);
    }
    { /* upside down from the start */ motion::Tracker t; const int16_t a[3] = { 0, 0, -4096 }, g[3] = {}; s = t.Update(a, g, 0); CHECK(Down(s, s.acceleration) < 2 && IsRotation(s)); }
}

static void TestRecording(const char *path) {
    std::FILE *f = std::fopen(path, "rb"); if (!f) { CHECK(f != nullptr); return; }
    /* The orientation from the gyroscope has to agree with the direction of gravity, unless a sign is wrong. Gravity only gets to correct it slowly. */
    float error[4] = {}; unsigned count = 0; motion::Tracker t[4]; uint8_t b[63]; uint32_t last = 0;
    while (std::fread(b, 1, sizeof(b), f) == sizeof(b)) {
        uint32_t c; int16_t v[6]; std::memcpy(&c, b, 4); std::memcpy(v, b + 0x30, 12); const uint32_t dt = last && c - last < 100 ? (c - last) * 1000 : 0; last = c; if (!v[0] && !v[1] && !v[2]) continue;
        for (int k = 0; k < 4; ++k) { int16_t g[3] = { v[3], v[4], v[5] }; if (k) g[k - 1] = -g[k - 1]; const auto s = t[k].Update(v, g, dt); const float l = std::sqrt(s.acceleration[0] * s.acceleration[0] + s.acceleration[1] * s.acceleration[1] + s.acceleration[2] * s.acceleration[2]); if (l > 0.9f && l < 1.1f) { error[k] += Down(s, s.acceleration); count += k == 0; } CHECK(IsRotation(s)); }
    }
    std::fclose(f); for (auto &e : error) e /= count;
    std::printf("recording: orientation is off by %.1f degrees on average; with the sign of x, y or z wrong %.1f %.1f %.1f\n", error[0], error[1], error[2], error[3]);
    CHECK(count > 500 && error[0] < 14);   /* fast movements at only 45 reports per second, so it can't be exact */
    for (int k = 1; k < 4; ++k) CHECK(error[k] > 1.3f * error[0]);
}

/* What the hid service does: a new entry in every list of a controller that's there. */
struct HidService {
    std::unique_ptr<HidSharedMemory> m = std::make_unique<HidSharedMemory>(); u64 number = 100;
    HidService() { std::memset(m.get(), 0, sizeof(*m)); }
    template<class L> static void Add(L &l, u64 number, auto fill) { const u64 next = (l.header.tail + 1) % 17; auto &e = l.storage[next]; __atomic_store_n(&e.sampling_number, number, __ATOMIC_RELEASE); std::atomic_thread_fence(std::memory_order_release); e.state.sampling_number = number; fill(e.state); std::atomic_thread_fence(std::memory_order_release); *(volatile u64 *)&l.header.buffer_count = 17; *(volatile u64 *)&l.header.tail = next; if (l.header.count < 16) *(volatile u64 *)&l.header.count = l.header.count + 1; }
    void Tick(int player) { auto &p = m->npad.entries[player].internal_state; p.style_set = HidNpadStyleTag_NpadFullKey; ++number; Add(p.full_key_lifo, number, [&](auto &s) { s.buttons = number * 3; s.attributes = 1; }); Add(p.system_ext_lifo, number, [&](auto &s) { s.buttons = number * 3; }); Add(p.joy_dual_left_six_axis_sensor_lifo, number, [&](auto &s) { s.attributes = 7; }); }
};
/* What a game does. */
template<class L> static int Read(const L &l, std::remove_cvref_t<decltype(l.storage[0].state)> *out, int max) {
    const u64 count = std::min<u64>(u64(*(const volatile u64 *)&l.header.count), u64(max)), tail = *(const volatile u64 *)&l.header.tail; std::atomic_thread_fence(std::memory_order_acquire);
    for (u64 i = 0; i < count; ++i) { const auto &e = l.storage[(tail + 17 - i) % 17]; const u64 a = __atomic_load_n(&e.sampling_number, __ATOMIC_ACQUIRE); std::memcpy(&out[i], &e.state, sizeof(out[i])); std::atomic_thread_fence(std::memory_order_acquire); if (a != __atomic_load_n(&e.sampling_number, __ATOMIC_RELAXED) || (i && out[i].sampling_number + 1 != out[i - 1].sampling_number)) return -1; }
    return count;
}

static void TestCopy() {
    HidService hid; auto game = std::make_unique<HidSharedMemory>(); std::memset(game.get(), 0xcc, sizeof(*game)); mitm::hid::SharedMemoryCopy copy; motion::Sample s = {}; s.delta_ns = 5'000'000; HidSixAxisSensorState v[16]; HidNpadCommonState b[16];
    copy.SetCopy(game.get()); CHECK(!copy.IsActive()); CHECK(!copy.AddMotion(0, Sensor::FullKey, s, 0));
    std::mt19937 rng(2); for (size_t i = offsetof(HidSharedMemory, unique_pad); i < offsetof(HidSharedMemory, npad); ++i) reinterpret_cast<u8 *>(hid.m.get())[i] = rng(); for (auto &e : hid.m->npad.entries) for (auto &x : e.pad) x = rng();
    copy.SetReal(hid.m.get()); CHECK(copy.IsActive() && std::memcmp(game.get(), hid.m.get(), sizeof(*game)) == 0);
    s64 now = 50'000; CHECK(!copy.AddMotion(1, Sensor::FullKey, s, now));     /* nobody there */
    hid.m->npad.entries[1].internal_state.battery_level[0] = 3; hid.Tick(1); copy.Update(false, now); auto &pad = game->npad.entries[1].internal_state;
    CHECK(Read(pad.full_key_lifo, b, 1) == 1 && b[0].buttons == hid.number * 3 && pad.battery_level[0] == 3 && Read(pad.joy_dual_left_six_axis_sensor_lifo, v, 16) == 1);
    for (int i = 0; i < 40; ++i) { now += 5; hid.Tick(1); copy.Update(i % 4 == 0, now); s.angle[0] = i; CHECK(copy.AddMotion(1, Sensor::FullKey, s, now)); CHECK(Read(pad.full_key_six_axis_sensor_lifo, v, 16) == std::min(i + 1, 16) && v[0].angle.x == i && v[0].delta_time == 5'000'000 && v[0].attributes == 1); }
    CHECK(!copy.AddMotion(0, Sensor::FullKey, s, now) && !copy.AddMotion(10, Sensor::FullKey, s, now));
    copy.Update(true, now); CHECK(v[0].angle.x == 39 && Read(pad.full_key_six_axis_sensor_lifo, v, 1) == 1 && v[0].angle.x == 39);     /* not overwritten by the full copy */
    CHECK(copy.AddMotion(1, Sensor::JoyLeft, s, now) && Read(pad.joy_dual_left_six_axis_sensor_lifo, v, 16) == 1 && v[0].attributes == 1 && v[0].sampling_number == hid.number + 1 && Read(pad.joy_left_six_axis_sensor_lifo, v, 16) == 1);
    HidSixAxisSensorState sys; CHECK(copy.GetSystemMotion(1, Sensor::FullKey, &sys) == 0 && copy.GetSystemMotion(1, Sensor::JoyLeft, &sys) == 16 && sys.attributes == 7);
    now += 200; CHECK(!copy.AddMotion(1, Sensor::FullKey, s, now));     /* the system stopped, e.g. for the HOME Menu */
    now += 1'000; copy.Update(false, now); CHECK(std::memcmp(game.get(), hid.m.get(), sizeof(*game)) == 0);      /* everything is as the system has it again */
    copy.SetReal(nullptr); CHECK(!copy.IsActive());
}

/* All three at once, as on the console. */
static void TestConcurrency() {
    HidService hid; auto game = std::make_unique<HidSharedMemory>(); mitm::hid::SharedMemoryCopy copy; copy.SetCopy(game.get()); copy.SetReal(hid.m.get()); std::atomic<bool> stop = false; std::atomic<s64> ticks = 0;
    const auto pause = [](int us) { std::this_thread::sleep_for(std::chrono::microseconds(us)); };
    std::thread service([&] { while (!stop) { hid.Tick(0); ++ticks; pause(150); } }), copier([&] { s64 now = 1; motion::Sample s = {}; while (!stop) { copy.Update(now % 20 == 0, now); s.angle[0] = now; copy.AddMotion(0, Sensor::FullKey, s, now); ++now; pause(40); } });
    unsigned reads = 0, bad = 0, wrong = 0, backwards = 0; u64 last = 0; const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(4); auto &pad = game->npad.entries[0].internal_state;
    while (std::chrono::steady_clock::now() < end) { HidNpadCommonState b[8]; HidSixAxisSensorState v[8]; const int n = Read(pad.full_key_lifo, b, 8), m = Read(pad.full_key_six_axis_sensor_lifo, v, 8); ++reads; bad += n < 0 || m < 0; for (int i = 0; i < n; ++i) wrong += b[i].buttons != b[i].sampling_number * 3; if (n > 0) { backwards += b[0].sampling_number < last; last = b[0].sampling_number; } pause(20); }
    stop = true; service.join(); copier.join(); std::printf("concurrency: %lld updates, %u reads, %u to be repeated, %u wrong, %u backwards\n", (long long)ticks, reads, bad, wrong, backwards);
    CHECK(reads > 1000 && ticks > 1000 && wrong == 0 && backwards == 0 && bad < reads / 200);
}

int main(int argc, char **argv) {
    TestTracker(); TestCopy(); TestConcurrency(); if (argc > 1) TestRecording(argv[1]);
    std::printf(g_failures ? "%d FAILURES\n" : "all motion tests passed\n", g_failures); return g_failures != 0;
}
