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

    /* Vibration, compared with what a console sent in a recording: pitch and strength (out of 1023) of both bands, then the bytes. */
    {
        struct { uint16_t lp, l, hp, h; const char *bytes; } recorded[] = { { 355, 0, 496, 0, "6301001f00" }, { 355, 6, 481, 2, "6319109e00" }, { 355, 11, 451, 2, "632d309c00" }, { 355, 25, 487, 2, "6365709e00" }, { 355, 44, 451, 9, "63b1305c02" }, { 361, 25, 457, 2, "6965909c00" }, { 364, 21, 451, 11, "6c5530dc02" }, { 370, 0, 472, 0, "7201801d00" }, { 373, 0, 457, 0, "7501901c00" }, { 373, 63, 451, 12, "75fd301c03" }, { 379, 154, 463, 26, "7b69f29c06" }, { 382, 48, 478, 2, "7ec1e09d00" }, { 384, 98, 481, 2, "8089119e00" }, { 385, 0, 490, 0, "8101a01e00" }, { 385, 86, 481, 2, "8159119e00" }, { 385, 54, 481, 2, "81d9109e00" }, { 386, 18, 481, 2, "8249109e00" }, { 387, 8, 481, 2, "8321109e00" }, { 388, 7, 481, 2, "841d109e00" }, { 388, 19, 481, 2, "844d109e00" }, { 388, 39, 481, 2, "849d109e00" }, { 391, 0, 496, 0, "8701001f00" }, { 394, 0, 481, 0, "8a01101e00" }, { 397, 254, 451, 38, "8df9339c09" }, { 406, 119, 451, 19, "96dd31dc04" } };
        for (const auto &r : recorded) {
            const auto scale = [](uint32_t v) { return uint16_t((v * 0xffff + 1022) / 1023); };
            uint8_t out[VibrationReportSize]; const auto want = Hex(r.bytes);
            const Vibration none = {}, v = { scale(r.l), scale(r.h), r.lp, r.hp };
            BuildVibrationReport(out, ProductIdProController2, 0, &v, &none, 1); CHECK(out[1] == 0x50 && out[0x11] == 0x50 && out[7] == 0 && out[0x17] == 0);
            CHECK(std::memcmp(out + 2, want.data(), 5) == 0);
        }
        uint8_t out[VibrationReportSize], idle[] = { 0x5a, 0x81, 0x01, 0x10, 0x1e, 0x00 };
        const Vibration full = { 0xffff, 0xffff }, tap = { 0x5555, 0 }, none = {}, several[3] = { tap, none, full };
        BuildVibrationReport(out, ProductIdJoyCon2Right, 0x3a, &full, &none, 1); CHECK(std::memcmp(out + 1, idle, 6) == 0 && out[0x12] == 0);
        const auto low = [](const uint8_t *d) { return d[1] >> 2 | (d[2] & 15) << 6; }; const auto high = [](const uint8_t *d) { return d[3] >> 6 | d[4] << 2; };
        BuildVibrationReport(out, ProductIdJoyCon2Left, 0, &full, &tap, 1); CHECK(out[1] == 0x50 && low(out + 2) == 808 && high(out + 2) == 380 && out[7] == 0 && out[17] == 0);
        BuildVibrationReport(out, ProductIdProController2, 0, several, several, 3); CHECK(out[1] == 0x70 && low(out + 2) == 341 && low(out + 7) == 0 && high(out + 7) == 0 && low(out + 0x1c) == 808 && out[0x21] == 0);
        BuildVibrationReport(out, ProductIdProController2, 0, &full, &tap, 1); CHECK(low(out + 2) == 808 && low(out + 0x12) == 341 && high(out + 0x12) == 2 && out[0x21] == 0);
    }
    CHECK(MakePitch(160.0f, 0) == 385 && MakePitch(320.0f, 0) == 481 && MakePitch(1e9f, 0) == MakePitch(1250.0f, 0) && MakePitch(1.0f, 0) == 193);
    { const float nan = __builtin_nanf(""); const Vibration v = MakeVibration(nan, nan, 7.0f, 0.0f), w = MakeVibration(-1.0f, 160.0f, 0.5f, 640.0f); CHECK(v.low == 0 && v.high == 0xffff && v.low_pitch == 385 && v.high_pitch == 481 && w.low == 0 && w.high == 0x7fff && w.high_pitch == 577); }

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
