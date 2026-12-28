/* Host-side tests: g++ -std=c++20 -I../mc_mitm/source/switch2 switch2_protocol_test.cpp ../mc_mitm/source/switch2/switch2_protocol.cpp && ./a.out [reports05.bin] */
#include "switch2_protocol.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
using namespace ams::switch2::protocol;

static int g_failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #x); ++g_failures; } } while (0)

static std::vector<uint8_t> Hex(const char *s) {
    std::vector<uint8_t> v;
    for (; s[0] && s[1]; s += 2) { char b[3] = { s[0], s[1], 0 }; v.push_back(static_cast<uint8_t>(std::strtoul(b, nullptr, 16))); }
    return v;
}

int main(int argc, char **argv) {
    /* Advertisements, captured from a Pro Controller 2. */
    uint16_t pid = 0; bool pairing = false;
    auto adv = Hex("53050100037e0569200001000000000000000f00000000000000");
    CHECK(ParseManufacturerData(adv.data(), adv.size(), &pid, &pairing) && pid == 0x2069 && pairing);
    auto rec = Hex("53050100037e05692000010" "05f1185ebf1480f00000000000000");
    CHECK(ParseManufacturerData(rec.data(), rec.size(), &pid, &pairing) && pid == 0x2069 && !pairing);
    auto other = Hex("4c0009081312c0a8b21c1b58160800314184e83c");
    CHECK(!ParseManufacturerData(other.data(), other.size(), &pid, &pairing));
    CHECK(!ParseManufacturerData(rec.data(), 8, &pid, &pairing));

    /* Commands must match what the console and PC sent byte for byte. */
    uint8_t cmd[MaxCommandSize];
    auto is = [&](size_t n, const char *hex) { auto v = Hex(hex); return n == v.size() && !std::memcmp(cmd, v.data(), n); };
    CHECK(is(BuildMemoryRead(cmd, MemoryFactoryInfo, 0x40),        "0291010400080000407e000000300100"));
    CHECK(is(BuildMemoryRead(cmd, MemoryPrimaryCalibration, 0x40), "0291010400080000407e000080300100"));
    CHECK(is(BuildMemoryRead(cmd, MemoryUserCalibration, 0x40),    "0291010400080000407e000040c01f00"));
    CHECK(is(BuildSetLeds(cmd, 1),                                 "09910107000800000100000000000000"));
    CHECK(is(BuildFeatureCommand(cmd, SubcommandFeatureMask, 0x2f),   "0c910102000400002f000000"));
    CHECK(is(BuildFeatureCommand(cmd, SubcommandFeatureEnable, 0x2f), "0c910104000400002f000000"));

    /* Padded response (Pro Controller 2) carrying the factory info block. */
    Response r; uint32_t addr; const uint8_t *data; size_t size;
    auto info = Hex("0000000000000000000000000000" "0201010410780000" "4000000000300100"
                    "010048454a373130303131323132343700007e056920010601232323a0a0a0e6e6e6323232ffffffffffffffffffffffffffffffffffffffffffffffffffffff");
    CHECK(ParseResponse(info.data(), info.size(), &r) && r.command == 0x02 && r.subcommand == 0x04);
    CHECK(ParseMemoryRead(r, &addr, &data, &size) && addr == MemoryFactoryInfo && size == 0x40);
    CHECK(data[FactoryInfoBodyColor] == 0x23 && data[FactoryInfoButtonColor] == 0xa0 && data[FactoryInfoGripColor] == 0x32);

    /* Unpadded response (Joy-Con 2 (R)) carrying the stick calibration. */
    auto jc = Hex("0201010410780000" "4000000080300100"
                  "02accaaa533555933009933009d2200dd2200dccacd9ccacd9d4422dd4422d8ff4488ff4480fffff" "149882a3b4499b944b" "ffffffffffffffffffffffffffffff");
    StickCalibration cal;
    CHECK(ParseResponse(jc.data(), jc.size(), &r) && ParseMemoryRead(r, &addr, &data, &size) && addr == MemoryPrimaryCalibration);
    CHECK(ParseStickCalibration(data + FactoryCalibrationStick, &cal) && cal.center.x == 0x814 && cal.center.y == 0x829);
    CHECK(cal.max.x == 0x4a3 && cal.max.y == 0x49b && cal.min.x == 0x49b && cal.min.y == 0x4b9);
    CHECK(!ParseResponse(jc.data(), 6, &r));
    CHECK(!ParseMemoryRead({ 0x02, 0x04, data - 8, 20 }, &addr, &data, &size));

    /* Blank calibration must be rejected. */
    uint8_t blank[0x40]; std::memset(blank, 0xff, sizeof(blank));
    CHECK(!ParseStickCalibration(blank, &cal));
    CHECK(!ParseUserStickCalibration(blank, sizeof(blank), false, &cal) && !ParseUserStickCalibration(blank, sizeof(blank), true, &cal));

    /* Stick scaling. */
    auto pro = Hex("b367832e665e3a065f");
    CHECK(ParseStickCalibration(pro.data(), &cal));
    auto s = NormalizeStick(cal.center, cal);                       CHECK(s.x == 0 && s.y == 0);
    s = NormalizeStick({ 0xfff, cal.center.y }, cal);               CHECK(s.x >= 32766 && s.y == 0);
    s = NormalizeStick({ 0x000, cal.center.y }, cal);               CHECK(s.x <= -32766 && s.y == 0);
    s = NormalizeStick({ cal.center.x, static_cast<uint16_t>(cal.center.y + cal.max.y) }, cal); CHECK(s.x == 0 && s.y >= 32766);
    s = NormalizeStick({ 0xfff, 0xfff }, cal);                      CHECK(s.x > 20000 && s.y > 20000 && s.x <= 32767 && s.y <= 32767);

    /* Battery levels recorded from real controllers: Pro Controller 2 at 7/9, Joy-Con 2 at 4/9. */
    PowerInfo power;
    auto native = Hex("001c000000b3c78432888338"); CHECK(ParsePowerInfo(native.data(), native.size(), &power) && power.level == 3 && !power.charging && !power.powered);
    native[1] = 0x10; CHECK(ParsePowerInfo(native.data(), native.size(), &power) && power.level == 2);
    native[1] = 0x27; CHECK(ParsePowerInfo(native.data(), native.size(), &power) && power.level == 4 && power.charging && power.powered);
    native[1] = 0x00; CHECK(ParsePowerInfo(native.data(), native.size(), &power) && power.level == 0);
    CHECK(!ParsePowerInfo(native.data(), 1, &power));

    /* UUIDs in either byte order. */
    uint8_t rev[16]; for (int i = 0; i < 16; ++i) rev[i] = CommandUuid.b[15 - i];
    CHECK(UuidEquals(rev, 16, CommandUuid) && UuidEquals(CommandUuid.b, 16, CommandUuid) && !UuidEquals(rev, 16, ServiceUuid) && !UuidEquals(rev, 2, CommandUuid));

    /* Vibration, compared with the encoder in SDL for every strength. */
    for (uint32_t amp = 0; amp <= 0xffff; amp += 0x101) {
        uint8_t out[VibrationReportSize]; BuildVibrationReport(out, ProductIdProController2, 0x23, { uint16_t(amp), uint16_t(0xffff - amp) }, { 0, uint16_t(amp) });
        const auto sdl = [](uint16_t hf, uint16_t ha, uint16_t lf, uint16_t la, uint8_t *d) { d[0] = hf & 0xff; d[1] = ((ha >> 4) & 0xfc) | ((hf >> 8) & 3); d[2] = (ha >> 12) | (lf << 4); d[3] = (la & 0xc0) | ((lf >> 4) & 0x3f); d[4] = la >> 8; };
        uint8_t want[42] = {}; want[1] = want[0x11] = 0x53; sdl(0x187, (0xffff - amp) * 29000 / 0xffff, 0x112, amp * 29000 / 0xffff, want + 2); sdl(0x187, amp * 29000 / 0xffff, 0x112, 0, want + 0x12);
        CHECK(std::memcmp(out, want, 42) == 0);
        BuildVibrationReport(out, ProductIdJoyCon2Right, 0, { 1, 2 }, { uint16_t(amp), 0 }); std::memset(want, 0, 42); want[1] = 0x50; sdl(0x187, 0, 0x112, amp * 29000 / 0xffff, want + 2); CHECK(std::memcmp(out, want, 42) == 0);
    }
    { const float nan = __builtin_nanf(""); const Vibration v = MakeVibration(nan, 7.0f), w = MakeVibration(-1.0f, 0.5f); CHECK(v.low == 0 && v.high == 0xffff && w.low == 0 && w.high == 0x7fff); }

    /* Optional: every input report from a real capture, 63 bytes each. */
    if (argc > 1) {
        std::FILE *f = std::fopen(argv[1], "rb"); uint8_t buf[63]; InputReport in; unsigned still = 0, with_motion = 0, n = 0, pressed = 0, moved = 0; uint32_t last = 0;
        auto left = Hex("b367832e665e3a065f"), right = Hex("2c0884d165632a2662"); StickCalibration cl, cr;
        CHECK(ParseStickCalibration(left.data(), &cl) && ParseStickCalibration(right.data(), &cr));
        while (f && std::fread(buf, 1, sizeof(buf), f) == sizeof(buf)) {
            CHECK(ParseInputReport05(buf, sizeof(buf), &in) && in.counter > last); last = in.counter;
            auto l = NormalizeStick(in.left, cl), rr = NormalizeStick(in.right, cr);
            moved += (l.x || l.y || rr.x || rr.y); pressed += in.buttons != 0; ++n;
            const double g2 = (double(in.accel[0]) * in.accel[0] + double(in.accel[1]) * in.accel[1] + double(in.accel[2]) * in.accel[2]) / (4096.0 * 4096.0); still += in.has_motion && g2 > 0.8 && g2 < 1.25; with_motion += in.has_motion;
            if (in.buttons && pressed == 1) std::printf("first button press: %08x\n", in.buttons);
        }
        std::printf("%u reports, %u with buttons, %u with stick movement, battery %u mV\n", n, pressed, moved, in.battery_mv);
        std::printf("%u with motion, %u of them near 1 G\n", with_motion, still); CHECK(with_motion > n * 9 / 10 && still > with_motion / 2);
        CHECK(n > 0 && moved == 0);
    }

    std::printf(g_failures ? "%d FAILED\n" : "all tests passed\n", g_failures);
    return g_failures != 0;
}
