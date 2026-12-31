/* Runs the Pro Controller 2 driver together with MissionControl's own emulation of a Pro Controller, and checks what the system gets to see and what the controller gets to do. */
#include "controllers/switch2_pro_controller.hpp"
#include "mcmitm_config.hpp"
#include <cstdarg>
using namespace ams; using namespace ams::controller; using namespace ams::switch2; using namespace ams::switch2::protocol;
static int g_failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); ++g_failures; } } while (0)
static mitm::MissionControlConfig g_config = {}; mitm::MissionControlConfig *mitm::GetGlobalConfig() { return &g_config; }
namespace ams::mitm { SetLanguage GetSystemLanguage() { return {}; } }
namespace ams::utils { bluetooth::Address BluetoothAddressReverse(bluetooth::Address a) { std::reverse(std::begin(a.address), std::end(a.address)); return a; } }
static std::vector<std::vector<u8>> g_reports; static bluetooth::Address g_to; static int g_wakes = 0, g_recorded = 0;
namespace ams::bluetooth::hid::report { void WriteHidDataReport(bluetooth::Address a, const u8 *d, size_t n) { g_to = a; g_reports.emplace_back(d, d + n); } void WriteHidSetReport(bluetooth::Address, u32) { } void WriteHidGetReport(bluetooth::Address, const u8 *, size_t) { } }
namespace ams::switch2 { void NotifyVibration() { ++g_wakes; } void RecordVibration(u32, const Vibration &) { ++g_recorded; } }
namespace ams::switch2::log { void Write(const char *, ...) { } void WriteHex(const char *, const void *, size_t) { } }
extern "C" { ::Result btdrvWriteHidData(BtdrvAddress, const BtdrvHidReport *) { CHECK(!"nothing may go to the real HID profile"); return 0; } ::Result btdrvSetHidReport(BtdrvAddress, BtdrvBluetoothHhReportType, const BtdrvHidReport *) { return 1; } ::Result btdrvGetHidReport(BtdrvAddress, u8, BtdrvBluetoothHhReportType) { return 1; } }

constexpr bluetooth::Address Address = { { 0x98, 0xe2, 0x55, 1, 2, 3 } };
static Switch2ProController Make() { return { Address, DefaultStickCalibration, DefaultStickCalibration }; }
static InputReport Rest() { InputReport r = {}; r.left = r.right = { 0x800, 0x800 }; r.has_motion = true; r.accel[2] = 4096; return r; }
static const std::vector<u8> &Send(Switch2ProController &c, const InputReport &r) { sim::now_ns += 5'000'000; c.Update(r); return g_reports.back(); }
static std::vector<u8> Command(Switch2ProController &c, u8 id, std::vector<u8> args = {}) { std::vector<u8> r(0x31); const u8 head[] = { 1, 0, 0, 1, 0x40, 0x40, 0, 1, 0x40, 0x40, id }; std::copy(std::begin(head), std::end(head), r.begin()); std::copy(args.begin(), args.end(), r.begin() + 11); const size_t n = g_reports.size(); CHECK(R_SUCCEEDED(c.HandleOutputDataReport(r.data(), r.size()))); CHECK(g_reports.size() == n + 1); return g_reports.back(); }
static u32 Buttons(const std::vector<u8> &r) { return r[3] | r[4] << 8 | r[5] << 16; }
static int X(const std::vector<u8> &r, int at) { return r[at] | (r[at + 1] & 15) << 8; } static int Y(const std::vector<u8> &r, int at) { return r[at + 1] >> 4 | r[at + 2] << 4; }
static s16 S(const std::vector<u8> &r, int at) { return s16(r[at] | r[at + 1] << 8); }

static void TestInput() {
    auto c = Make(); CHECK(R_SUCCEEDED(c.Initialize())); auto r = Send(c, Rest());
    CHECK(r.size() == 0x31 && r[0] == 0x30 && Buttons(r) == 0 && std::abs(X(r, 6) - 0x7ff) <= 1 && std::abs(Y(r, 6) - 0x7ff) <= 1 && std::abs(X(r, 9) - 0x7ff) <= 1 && (r[2] >> 5) == 4 && !std::memcmp(&g_to, &Address, 6));
    const u8 first = r[1]; r = Send(c, Rest()); CHECK(u8(first + 1) == r[1]);
    for (int bit = 0; bit < 32; ++bit) { auto in = Rest(); in.buttons = 1u << bit; r = Send(c, in); const bool known = bit < 24 && bit != 4 && bit != 5 && bit != 14 && bit != 15 && bit != 20 && bit != 21; CHECK(Buttons(r) == (known ? 1u << bit : 0)); }
    { auto in = Rest(); in.left = { 0xfff, 0x800 }; in.right = { 0x800, 0 }; r = Send(c, in); CHECK(X(r, 6) == 0xfff && std::abs(Y(r, 6) - 0x7ff) <= 1 && std::abs(X(r, 9) - 0x7ff) <= 1 && Y(r, 9) == 0); }
    { auto in = Rest(); in.buttons = Button_Minus | Button_Up; r = Send(c, in); CHECK(Buttons(r) & Button_Capture); }   /* the usual combinations */
}

static void TestMotion() {
    auto c = Make(); CHECK(R_SUCCEEDED(c.Initialize())); auto r = Send(c, Rest()); for (int i = 13; i < 49; ++i) CHECK(r[i] == 0);     /* the system has to switch the sensors on first */
    r = Command(c, 0x40, { 1 }); CHECK(r[0] == 0x21 && r[14] == 0x40);
    for (int i = 0; i < 300; ++i) { auto in = Rest(); in.gyro[0] = -20; in.gyro[2] = 10; r = Send(c, in); }
    CHECK(S(r, 13) == 0 && S(r, 15) == 0 && std::abs(S(r, 17) - 4096) < 5 && std::abs(S(r, 19)) < 2 && std::abs(S(r, 23)) < 2);     /* 1 G upwards, no drift */
    CHECK(!std::memcmp(&r[13], &r[25], 12) && !std::memcmp(&r[13], &r[37], 12));
    { auto in = Rest(); in.accel[0] = 0; in.accel[1] = 4096; in.accel[2] = 0; r = Send(c, in); CHECK(std::abs(S(r, 13) - 4096) < 5 && S(r, 17) == 0); }     /* standing on its handles: x is forward */
    { auto in = Rest(); in.accel[0] = 4096; in.accel[1] = in.accel[2] = 0; r = Send(c, in); CHECK(std::abs(S(r, 15) + 4096) < 5); }                             /* on its left side: y is left */
    { auto in = Rest(); in.gyro[0] = -20 + 1638; in.gyro[2] = 10; r = Send(c, in); CHECK(std::abs(S(r, 21) + 100 * 13371 / 936) < 12 && std::abs(S(r, 19)) < 3 && std::abs(S(r, 23)) < 3); }   /* 100 degrees per second */
    { auto in = Rest(); in.gyro[0] = -20; in.gyro[2] = 10 + 1638; r = Send(c, in); CHECK(std::abs(S(r, 23) - 100 * 13371 / 936) < 12); }
    /* The newer format is a rotation instead of a speed. */
    Command(c, 0x40, { 3 }); for (int i = 0; i < 200; ++i) { auto in = Rest(); in.gyro[0] = -20; in.gyro[2] = 10; r = Send(c, in); } CHECK(std::abs(S(r, 17) - 4096) < 5 && (r[19] & 3) == 2);
}

static void TestSetup() {
    auto c = Make(); CHECK(R_SUCCEEDED(c.Initialize())); auto r = Command(c, 2); CHECK(r[0] == 0x21 && r[13] == 0x82 && r[14] == 2 && r[17] == 6);
    r = Command(c, 0x10, { 0x3d, 0x60, 0, 0, 0x12 }); CHECK(r[13] == 0x90 && r[15] == 0x3d && r[20] == 0xff && r[21] == 0xf7);
    CHECK(c.GetLights() == 0); Command(c, 0x30, { 0x10 }); CHECK(c.GetLights() == 1); Command(c, 0x30, { 0x03 }); CHECK(c.GetLights() == 3);
    Command(c, 3, { 0x30 }); CHECK(Send(c, Rest())[0] == 0x30); CHECK(R_FAILED(c.HandleOutputDataReport(r.data(), 3)));
}

/* As the system does it: three steps, 7 bits for the first and 5 bits for what changes after it. */
static void TestVibration() {
    auto c = Make(); CHECK(R_SUCCEEDED(c.Initialize())); g_wakes = g_recorded = 0;
    const auto out = [&](u32 left, u32 right) { u8 b[10] = { 0x10, 0 }; std::memcpy(b + 2, &left, 4); std::memcpy(b + 6, &right, 4); sim::now_ns += 15'000'000; CHECK(R_SUCCEEDED(c.HandleOutputDataReport(b, sizeof(b)))); };
    out(0x40400100, 0x40400100); CHECK(c.GetMotors()[0].GetCount() == 0 && g_wakes == 0);    /* silence */
    SwitchEncodedVibrationSamples e = {}; e.three5bit.packet_type = 3; e.three5bit.amfm_5bit_lo_0 = 1; e.three5bit.amfm_5bit_lo_1 = 5; e.three5bit.amfm_5bit_lo_2 = 3; e.three5bit.amfm_5bit_hi_0 = e.three5bit.amfm_5bit_hi_1 = e.three5bit.amfm_5bit_hi_2 = 0;
    u32 word; std::memcpy(&word, &e, 4); out(word, 0x40400100); CHECK(c.GetMotors()[0].GetCount() == 3 && c.GetMotors()[1].GetCount() == 0 && g_wakes == 1);
    vibration::Sender sender; vibration::Packet p; const s64 now = sim::now_ns / 1'000'000; CHECK(sender.GetNext(&p, &c.GetMotors()[0], &c.GetMotors()[1], { "", 8, 2, 5, 3, false }, now));
    CHECK(p.count == 3 && p.left[0].low == 0xffff && std::abs(p.left[1].low - 0x4000) < 0x100 && std::abs(p.left[2].low - 0x8000) < 0x100 && p.left[0].high == 0 && p.left[0].low_pitch == 385 && p.right[0].low == 0);
    g_config.general.enable_rumble = false; auto quiet = Make(); CHECK(R_SUCCEEDED(quiet.Initialize())); u8 b[10] = { 0x10 }; std::memcpy(b + 2, &word, 4); quiet.HandleOutputDataReport(b, 10); CHECK(quiet.GetMotors()[0].GetCount() == 0); g_config.general.enable_rumble = true;
}

int main() {
    g_config.general.enable_rumble = g_config.general.enable_motion = g_config.general.enable_button_combos = true;
    TestInput(); TestMotion(); TestSetup(); TestVibration(); CHECK(fs::g_open == 0);
    { sim::no_card = true; auto c = Make(); CHECK(R_FAILED(c.Initialize())); }  /* must not take the system down */
    std::printf(g_failures ? "%d FAILURES\n" : "all Pro Controller 2 driver tests passed\n", g_failures); return g_failures != 0;
}
