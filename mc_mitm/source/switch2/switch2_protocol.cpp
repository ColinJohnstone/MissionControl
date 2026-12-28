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
#include "switch2_protocol.hpp"
#include <cstring>
#include <cmath>

namespace ams::switch2::protocol {

    namespace {

        constexpr uint16_t Read16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
        constexpr uint32_t Read32(const uint8_t *p) { return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24); }

        constexpr RawStick ReadPacked12(const uint8_t *p) {
            return { static_cast<uint16_t>(p[0] | ((p[1] & 0x0f) << 8)), static_cast<uint16_t>((p[1] >> 4) | (p[2] << 4)) };
        }

        constexpr float StickDeadzone = 0.10f;

    }

    const Uuid128 &GetExtResponseUuid(uint16_t pid) {
        switch (pid) {
            case ProductIdJoyCon2Left:  return ExtResponseUuidL;
            case ProductIdJoyCon2Right: return ExtResponseUuidR;
            default:                    return ExtResponseUuidPro;
        }
    }

    const Uuid128 &GetNativeReportUuid(uint16_t pid) {
        switch (pid) {
            case ProductIdJoyCon2Left:  return NativeReportUuidL;
            case ProductIdJoyCon2Right: return NativeReportUuidR;
            default:                    return NativeReportUuidPro;
        }
    }

    bool UuidEquals(const uint8_t *uuid, size_t size, const Uuid128 &reference) {
        if (size != sizeof(reference.b)) {
            return false;
        }
        bool forward = true, reverse = true;
        for (size_t i = 0; i < sizeof(reference.b); ++i) {
            forward = forward && (uuid[i] == reference.b[i]);
            reverse = reverse && (uuid[i] == reference.b[sizeof(reference.b) - 1 - i]);
        }
        return forward || reverse;
    }

    bool ParseManufacturerData(const uint8_t *data, size_t size, uint16_t *out_pid, bool *out_pairing, uint8_t *out_host) {
        if (size < 0x12 || Read16(data) != 0x0553 || Read16(data + 0x5) != 0x057e) {
            return false;
        }

        const uint16_t pid = Read16(data + 0x7);
        if (!IsSupportedProductId(pid)) {
            return false;
        }

        bool has_host = false;
        for (size_t i = 0; i < 6; ++i) {
            has_host = has_host || (data[0xc + i] != 0);
        }

        *out_pid = pid;
        *out_pairing = !has_host;
        if (out_host) {
            std::memcpy(out_host, data + 0xc, 6);
        }
        return true;
    }

    bool ParseInputReport05(const uint8_t *data, size_t size, InputReport *out) {
        if (size < InputReport05MinSize) {
            return false;
        }

        out->counter      = Read32(data);
        out->buttons      = Read32(data + 0x4);
        out->left         = ReadPacked12(data + 0xa);
        out->right        = ReadPacked12(data + 0xd);
        out->battery_mv   = Read16(data + 0x1f);
        out->charge_state = data[0x21];

        out->has_motion = false;
        if (size >= 0x3c) {
            for (size_t i = 0; i < 3; ++i) {
                out->accel[i] = static_cast<int16_t>(Read16(data + 0x30 + 2 * i));
                out->gyro[i]  = static_cast<int16_t>(Read16(data + 0x36 + 2 * i));
                out->has_motion = out->has_motion || out->accel[i] != 0;
            }
        }
        return true;
    }

    bool ParseStickCalibration(const uint8_t data[9], StickCalibration *out) {
        const StickCalibration c = { ReadPacked12(data), ReadPacked12(data + 3), ReadPacked12(data + 6) };

        /* Reject blank (0xff filled) or implausible values, which would otherwise produce a stuck or oversensitive stick. */
        const auto center_ok = [](uint16_t v) { return v >= 0x400 && v <= 0xc00; };
        const auto range_ok  = [](uint16_t v) { return v >= 0x200 && v <= 0x900; };
        if (!center_ok(c.center.x) || !center_ok(c.center.y) || !range_ok(c.max.x) || !range_ok(c.max.y) || !range_ok(c.min.x) || !range_ok(c.min.y)) {
            return false;
        }

        *out = c;
        return true;
    }

    bool ParseUserStickCalibration(const uint8_t *block, size_t size, bool secondary, StickCalibration *out) {
        const size_t offset = secondary ? 0x20 : 0x0;
        if (size < offset + 2 + 9 || block[offset] != 0xb2 || block[offset + 1] != 0xa1) {
            return false;
        }
        return ParseStickCalibration(block + offset + 2, out);
    }

    Stick NormalizeStick(RawStick raw, const StickCalibration &c) {
        const auto axis = [](int v, int center, int max, int min) {
            const int d = v - center;
            return static_cast<float>(d) / static_cast<float>(d >= 0 ? max : min);
        };

        const float x = axis(raw.x, c.center.x, c.max.x, c.min.x);
        const float y = axis(raw.y, c.center.y, c.max.y, c.min.y);
        const float magnitude = std::sqrt(x * x + y * y);
        if (magnitude <= StickDeadzone) {
            return { 0, 0 };
        }

        const float scaled = std::fmin((magnitude - StickDeadzone) / (1.0f - StickDeadzone), 1.0f);
        const float factor = 32767.0f * scaled / magnitude;
        return { static_cast<int32_t>(x * factor), static_cast<int32_t>(y * factor) };
    }

    bool ParsePowerInfo(const uint8_t *report, size_t size, PowerInfo *out) {
        if (size < 2) {
            return false;
        }
        const int level = (report[1] >> 2) & 0xf;   /* 0..9 */
        if (level > 9) {
            return false;
        }
        *out = { (report[1] & 0x01) != 0, (report[1] & 0x02) != 0, (level * 4 + 4) / 9 };
        return true;
    }

    size_t BuildCommand(uint8_t *out, uint8_t command, uint8_t subcommand, const void *data, size_t size) {
        const uint8_t header[8] = { command, 0x91, 0x01, subcommand, 0x00, static_cast<uint8_t>(size), 0x00, 0x00 };
        std::memcpy(out, header, sizeof(header));
        if (size) {
            std::memcpy(out + sizeof(header), data, size);
        }
        return sizeof(header) + size;
    }

    size_t BuildMemoryRead(uint8_t *out, uint32_t address, uint8_t size) {
        const uint8_t data[8] = { size, 0x7e, 0x00, 0x00, static_cast<uint8_t>(address), static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 24) };
        return BuildCommand(out, CommandMemory, SubcommandMemoryRead, data, sizeof(data));
    }

    size_t BuildSetLeds(uint8_t *out, uint8_t pattern) {
        const uint8_t data[8] = { pattern };
        return BuildCommand(out, CommandLed, SubcommandLedPattern, data, sizeof(data));
    }

    size_t BuildFeatureCommand(uint8_t *out, uint8_t subcommand, uint8_t flags) {
        const uint8_t data[4] = { flags };
        return BuildCommand(out, CommandFeature, subcommand, data, sizeof(data));
    }

    size_t BuildPairingAddress(uint8_t *out, const uint8_t host[6]) {
        /* The console gives two addresses, the second being one lower than its own. */
        uint8_t data[14] = { 0x00, 0x02 };
        for (size_t i = 0; i < 6; ++i) {
            data[2 + i] = data[8 + i] = host[5 - i];
        }
        --data[8];
        return BuildCommand(out, CommandPairing, SubcommandPairingAddress, data, sizeof(data));
    }

    size_t BuildPairingKey(uint8_t *out, const uint8_t key[16]) {
        uint8_t data[17] = {};
        std::memcpy(data + 1, key, 16);
        return BuildCommand(out, CommandPairing, SubcommandPairingKey, data, sizeof(data));
    }

    size_t BuildPairingConfirm(uint8_t *out, const uint8_t challenge[16]) {
        uint8_t data[17] = {};
        std::memcpy(data + 1, challenge, 16);
        return BuildCommand(out, CommandPairing, SubcommandPairingConfirm, data, sizeof(data));
    }

    size_t BuildPairingStore(uint8_t *out) {
        const uint8_t data[1] = {};
        return BuildCommand(out, CommandPairing, SubcommandPairingStore, data, sizeof(data));
    }

    size_t BuildVibrationSetup(uint8_t *out) {
        const uint8_t data[20] = { 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x35, 0x00, 0x46 };
        return BuildCommand(out, CommandVibration, SubcommandVibrationData, data, sizeof(data));
    }

    size_t BuildPlaySample(uint8_t *out, uint8_t sample) {
        const uint8_t data[4] = { sample };
        return BuildCommand(out, CommandVibration, SubcommandPlaySample, data, sizeof(data));
    }

    const Uuid128 &GetVibrationUuid(uint16_t pid) {
        return pid == ProductIdJoyCon2Left ? VibrationUuidL : pid == ProductIdJoyCon2Right ? VibrationUuidR : VibrationUuidPro;
    }

    uint16_t MakePitch(float hz, uint16_t fallback) {
        /* 96 steps per octave, starting from 10 Hz. Written so that anything that isn't a sensible number ends up as the default. */
        if (!(hz > 0.0f)) {
            return fallback;
        }
        const float clamped = hz < 40.0f ? 40.0f : hz > 1250.0f ? 1250.0f : hz;
        return static_cast<uint16_t>(96.0f * std::log2(clamped / 10.0f) + 1.5f);
    }

    Vibration MakeVibration(float low, float low_hz, float high, float high_hz) {
        const auto convert = [](float value) -> uint16_t { return value > 0.0f ? static_cast<uint16_t>((value < 1.0f ? value : 1.0f) * 65535.0f) : 0; };
        return { convert(low), convert(high), MakePitch(low_hz, VibrationLowDefault), MakePitch(high_hz, VibrationHighDefault) };
    }

    void BuildVibrationReport(uint8_t out[VibrationReportSize], uint16_t pid, uint8_t sequence, const VibrationSamples &samples, size_t count, uint32_t scale) {
        /* The motors can be driven harder than is good for them. These are within what BlueRetro has been using. */
        constexpr uint32_t MaxLow = 808, MaxHigh = 380;

        /* Pitch and amplitude of the low band, then the same for the high band, 10 bits each. */
        const auto encode = [&](uint8_t *dst, const Vibration &vibration) {
            uint32_t low = vibration.low * scale / 0xffff, high = vibration.high * scale / 0xffff;
            low  = low  < MaxLow  ? low  : MaxLow;
            high = high < MaxHigh ? high : MaxHigh;
            if (vibration.low != 0 || vibration.high != 0) {
                /* A console never leaves either band entirely silent while vibrating. */
                low  = low  > 2 ? low  : 2;
                high = high > 2 ? high : 2;
            }
            const uint32_t low_pitch = vibration.low_pitch & 0x3ff, high_pitch = vibration.high_pitch & 0x3ff;
            dst[0] = low_pitch & 0xff;
            dst[1] = (low_pitch >> 8) | ((low & 0x3f) << 2);
            dst[2] = (low >> 6) | ((high_pitch & 0xf) << 4);
            dst[3] = (high_pitch >> 4) | ((high & 0x3) << 6);
            dst[4] = high >> 2;
        };
        const auto fill = [&](uint8_t *dst, const Vibration *source) {
            dst[0] = 0x40 | (count << 4) | (sequence & 0xf);
            for (size_t i = 0; i < count; ++i) {
                encode(dst + 1 + 5 * i, source[i]);
            }
        };

        std::memset(out, 0, VibrationReportSize);
        if (pid == ProductIdProController2) {
            fill(out + 0x01, samples.left);
            fill(out + 0x11, samples.right);
        } else {
            fill(out + 0x01, pid == ProductIdJoyCon2Left ? samples.left : samples.right);
        }
    }

    bool IsHostAddress(const uint8_t advertised[6], const uint8_t host[6]) {
        for (size_t i = 1; i < 6; ++i) {
            if (advertised[i] != host[5 - i]) {
                return false;
            }
        }
        return advertised[0] == host[5] || advertised[0] == static_cast<uint8_t>(host[5] - 1);
    }

    bool ParseResponse(const uint8_t *data, size_t size, Response *out) {
        constexpr size_t PaddingSize = 0xe;
        size_t offset = 0;
        if (size >= PaddingSize + 8 && data[0] == 0) {
            offset = PaddingSize;
        }
        if (size < offset + 8 || data[offset] == 0 || data[offset + 1] != 0x01) {
            return false;
        }

        *out = { data[offset], data[offset + 3], data + offset + 8, size - offset - 8 };
        return true;
    }

    bool ParseMemoryRead(const Response &response, uint32_t *out_address, const uint8_t **out_data, size_t *out_size) {
        if (response.command != CommandMemory || response.subcommand != SubcommandMemoryRead || response.size < 8) {
            return false;
        }
        const size_t length = response.data[0];
        if (length == 0 || response.size < 8 + length) {
            return false;
        }
        *out_address = Read32(response.data + 4);
        *out_data    = response.data + 8;
        *out_size    = length;
        return true;
    }

}
