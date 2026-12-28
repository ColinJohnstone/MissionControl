/*
 * Copyright (c) 2020-2026 ndeadly
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

/* Switch 2 controller wire protocol. Deliberately free of Switch/Atmosphere dependencies so it can be unit tested on a PC. */
/* Protocol reference: https://github.com/ndeadly/switch2_controller_research */

#include <cstdint>
#include <cstddef>

namespace ams::switch2::protocol {

    constexpr uint16_t ProductIdJoyCon2Right   = 0x2066;
    constexpr uint16_t ProductIdJoyCon2Left    = 0x2067;
    constexpr uint16_t ProductIdProController2 = 0x2069;

    constexpr bool IsSupportedProductId(uint16_t pid) {
        return pid == ProductIdJoyCon2Right || pid == ProductIdJoyCon2Left || pid == ProductIdProController2;
    }

    /* 128-bit UUIDs, stored in the order they are written in documentation (big-endian). */
    struct Uuid128 { uint8_t b[16]; };

    constexpr Uuid128 ServiceUuid         = {{ 0xab,0x7d,0xe9,0xbe,0x89,0xfe,0x49,0xad,0x82,0x8f,0x11,0x8f,0x09,0xdf,0x7f,0xd0 }};
    constexpr Uuid128 InputReport05Uuid   = {{ 0xab,0x7d,0xe9,0xbe,0x89,0xfe,0x49,0xad,0x82,0x8f,0x11,0x8f,0x09,0xdf,0x7f,0xd2 }};
    constexpr Uuid128 CommandUuid         = {{ 0x64,0x9d,0x4a,0xc9,0x8e,0xb7,0x4e,0x6c,0xaf,0x44,0x1e,0xa5,0x4f,0xe5,0xf0,0x05 }};
    constexpr Uuid128 ResponseUuid        = {{ 0xc7,0x65,0xa9,0x61,0xd9,0xd8,0x4d,0x36,0xa2,0x0a,0x53,0x15,0xb1,0x11,0x83,0x6a }};
    constexpr Uuid128 ExtResponseUuidL    = {{ 0x63,0xa3,0x81,0x0f,0xae,0xc7,0x47,0x4b,0x90,0x10,0x3d,0x52,0x40,0x3c,0xb9,0x96 }};
    constexpr Uuid128 ExtResponseUuidR    = {{ 0x64,0x0c,0xa5,0x8e,0x0e,0x88,0x41,0x0c,0xa7,0xf3,0x42,0x6f,0xaf,0x2b,0x69,0x0b }};
    constexpr Uuid128 ExtResponseUuidPro  = {{ 0x50,0x6d,0x9f,0x7d,0x42,0x78,0x4e,0x95,0xa5,0x49,0x32,0x6b,0xa7,0x76,0x57,0xe0 }};

    constexpr Uuid128 VibrationUuidL      = {{ 0x28,0x93,0x26,0xcb,0xa4,0x71,0x48,0x5d,0xa8,0xf4,0x24,0x0c,0x14,0xf1,0x82,0x41 }};
    constexpr Uuid128 VibrationUuidR      = {{ 0xfa,0x19,0xb0,0xfb,0xcd,0x1f,0x46,0xa7,0x84,0xa1,0xbb,0xb0,0x9e,0x00,0xc1,0x49 }};
    constexpr Uuid128 VibrationUuidPro    = {{ 0xcc,0x48,0x3f,0x51,0x92,0x58,0x42,0x7d,0xa9,0x39,0x63,0x0c,0x31,0xf7,0x2b,0x05 }};

    constexpr Uuid128 NativeReportUuidL   = {{ 0xcc,0x1b,0xbb,0xb5,0x73,0x54,0x4d,0x32,0xa7,0x16,0xa8,0x1c,0xb2,0x41,0xa3,0x2a }};
    constexpr Uuid128 NativeReportUuidR   = {{ 0xd5,0xa9,0xe0,0x1e,0x2f,0xfc,0x4c,0xca,0xb2,0x0c,0x8b,0x67,0x14,0x2b,0xf4,0x42 }};
    constexpr Uuid128 NativeReportUuidPro = {{ 0x74,0x92,0x86,0x6c,0xec,0x3e,0x46,0x19,0x82,0x58,0x32,0x75,0x5f,0xfc,0xc0,0xf8 }};

    const Uuid128 &GetExtResponseUuid(uint16_t pid);
    const Uuid128 &GetNativeReportUuid(uint16_t pid);

    /* Compares a UUID from the system against one of the above, accepting either byte order. */
    bool UuidEquals(const uint8_t *uuid, size_t size, const Uuid128 &reference);

    enum Button : uint32_t {
        Button_Y        = 1u << 0,  Button_X      = 1u << 1,  Button_B       = 1u << 2,  Button_A       = 1u << 3,
        Button_RightSR  = 1u << 4,  Button_RightSL = 1u << 5, Button_R       = 1u << 6,  Button_ZR      = 1u << 7,
        Button_Minus    = 1u << 8,  Button_Plus   = 1u << 9,  Button_StickR  = 1u << 10, Button_StickL  = 1u << 11,
        Button_Home     = 1u << 12, Button_Capture = 1u << 13, Button_C      = 1u << 14,
        Button_Down     = 1u << 16, Button_Up     = 1u << 17, Button_Right   = 1u << 18, Button_Left    = 1u << 19,
        Button_LeftSR   = 1u << 20, Button_LeftSL = 1u << 21, Button_L       = 1u << 22, Button_ZL      = 1u << 23,
        Button_GR       = 1u << 24, Button_GL     = 1u << 25, Button_Headset = 1u << 28,
    };

    struct RawStick { uint16_t x, y; };

    struct InputReport {
        uint32_t counter;
        uint32_t buttons;
        RawStick left, right;
        uint16_t battery_mv;
        uint8_t  charge_state;
        bool     has_motion;         /* false until the sensors deliver something */
        int16_t  accel[3], gyro[3];  /* x right, y forward, z up; 8G and 2000 degrees per second at 32767 */
    };

    struct StickCalibration {
        RawStick center, max, min;   /* max/min are distances from the center */
    };

    struct Stick { int32_t x, y; };  /* -32767 .. 32767, up/right positive */

    constexpr StickCalibration DefaultStickCalibration = { { 0x800, 0x800 }, { 0x5e0, 0x5e0 }, { 0x5e0, 0x5e0 } };

    constexpr size_t InputReport05MinSize = 0x2a;

    /* Advertisement manufacturer data, starting from the company id. Returns true for a supported controller. */
    /* out_pairing is set when the controller isn't calling out to a specific console, i.e. the sync button was held. */
    /* out_host receives the address of that console, last byte first. */
    bool ParseManufacturerData(const uint8_t *data, size_t size, uint16_t *out_pid, bool *out_pairing, uint8_t *out_host = nullptr);

    bool ParseInputReport05(const uint8_t *data, size_t size, InputReport *out);
    bool ParseStickCalibration(const uint8_t data[9], StickCalibration *out);
    Stick NormalizeStick(RawStick raw, const StickCalibration &calibration);

    struct PowerInfo { bool powered, charging; int level; };   /* level is 0..4, as used by the console */

    /* The controller's own report format carries its battery level. The voltage in report 0x05 doesn't map to a level in any obvious way. */
    bool ParsePowerInfo(const uint8_t *native_report, size_t size, PowerInfo *out);

    /* Commands. All builders return the number of bytes written. */
    constexpr size_t MaxCommandSize = 0x20;
    constexpr size_t MemoryReadSize = 0x40;

    constexpr uint8_t CommandMemory  = 0x02, SubcommandMemoryRead    = 0x04;
    constexpr uint8_t CommandLed     = 0x09, SubcommandLedPattern    = 0x07;
    constexpr uint8_t CommandFeature = 0x0c, SubcommandFeatureMask   = 0x02, SubcommandFeatureEnable = 0x04;

    constexpr uint8_t CommandPairing = 0x15, SubcommandPairingAddress = 0x01, SubcommandPairingConfirm = 0x02, SubcommandPairingStore = 0x03, SubcommandPairingKey = 0x04;

    constexpr uint8_t CommandVibration = 0x0a, SubcommandPlaySample = 0x02, SubcommandVibrationData = 0x08;
    constexpr uint8_t SampleConnected  = 0x03;

    constexpr uint8_t FeatureButtons = 0x01, FeatureSticks = 0x02, FeatureMotion = 0x04, FeatureRumble = 0x20;

    size_t BuildCommand(uint8_t *out, uint8_t command, uint8_t subcommand, const void *data, size_t size);
    size_t BuildMemoryRead(uint8_t *out, uint32_t address, uint8_t size);
    size_t BuildSetLeds(uint8_t *out, uint8_t pattern);
    size_t BuildFeatureCommand(uint8_t *out, uint8_t subcommand, uint8_t flags);

    /* Makes the controller remember a console, so that it calls out for it when a button is pressed. In order: address, key, confirm, store. */
    size_t BuildPairingAddress(uint8_t *out, const uint8_t host[6]);
    size_t BuildPairingKey(uint8_t *out, const uint8_t key[16]);
    size_t BuildPairingConfirm(uint8_t *out, const uint8_t challenge[16]);
    size_t BuildPairingStore(uint8_t *out);

    size_t BuildVibrationSetup(uint8_t *out);
    size_t BuildPlaySample(uint8_t *out, uint8_t sample);

    /* Vibration goes to a characteristic of its own. The layout was worked out from a recording of a console (captures/usb in switch2_controller_research), */
    /* the strength limit is the one used by SDL (SDL_hidapi_switch2.c). */
    constexpr size_t VibrationReportSize = 0x2a;
    constexpr uint16_t VibrationLowDefault = 385, VibrationHighDefault = 481;   /* 160 and 320 Hz */
    struct Vibration {
        uint16_t low = 0, high = 0;             /* amplitudes, 0xffff being the strongest a game can ask for */
        uint16_t low_pitch = VibrationLowDefault, high_pitch = VibrationHighDefault;
    };
    const Uuid128 &GetVibrationUuid(uint16_t pid);
    /* A packet holds up to three samples per motor, to be played one after the other. scale is the amplitude (out of 1023) to use for the strongest vibration. */
    constexpr size_t MaxVibrationSamples = 3;
    struct VibrationSamples { Vibration left[MaxVibrationSamples], right[MaxVibrationSamples]; };
    void BuildVibrationReport(uint8_t out[VibrationReportSize], uint16_t pid, uint8_t sequence, const VibrationSamples &samples, size_t count, uint32_t scale);
    Vibration MakeVibration(float low, float low_hz, float high, float high_hz);
    uint16_t MakePitch(float hz, uint16_t fallback);

    /* Compares the address from an advertisement with that of a console. */
    bool IsHostAddress(const uint8_t advertised[6], const uint8_t host[6]);

    struct Response {
        uint8_t command, subcommand;
        const uint8_t *data;
        size_t size;
    };

    /* Handles both response layouts, one of which has 14 bytes of zero padding in front. */
    bool ParseResponse(const uint8_t *data, size_t size, Response *out);
    bool ParseMemoryRead(const Response &response, uint32_t *out_address, const uint8_t **out_data, size_t *out_size);

    constexpr uint32_t MemoryFactoryInfo          = 0x13000;
    constexpr uint32_t MemoryPrimaryCalibration   = 0x13080;
    constexpr uint32_t MemorySecondaryCalibration = 0x130c0;
    constexpr uint32_t MemoryUserCalibration      = 0x1fc040;

    constexpr size_t FactoryInfoBodyColor    = 0x19;
    constexpr size_t FactoryInfoButtonColor  = 0x1c;
    constexpr size_t FactoryInfoGripColor    = 0x22;
    constexpr size_t FactoryCalibrationStick = 0x28;

    /* User calibration block: the primary stick is at +0x0, the secondary at +0x20, each preceded by a magic value. */
    bool ParseUserStickCalibration(const uint8_t *block, size_t size, bool secondary, StickCalibration *out);

}
