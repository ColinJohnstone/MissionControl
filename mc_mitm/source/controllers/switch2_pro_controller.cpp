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
#include "switch2_pro_controller.hpp"
#include "../switch2/switch2_log.hpp"
#include "../switch2/switch2_manager.hpp"

namespace ams::controller {

    namespace {

        using namespace switch2::protocol;

        /* The first 24 buttons are arranged like those of a Pro Controller, apart from C. It doesn't have the ones on the rails of Joy-Con either. */
        constexpr u32 ButtonsMask = 0x00ffffff & ~(Button_C | BIT(15) | Button_LeftSL | Button_LeftSR | Button_RightSL | Button_RightSR);
        static_assert(static_cast<u32>(SwitchButton::A) == Button_A && static_cast<u32>(SwitchButton::ZR) == Button_ZR && static_cast<u32>(SwitchButton::Plus) == Button_Plus && static_cast<u32>(SwitchButton::StickL) == Button_StickL);
        static_assert(static_cast<u32>(SwitchButton::Capture) == Button_Capture && static_cast<u32>(SwitchButton::Down) == Button_Down && static_cast<u32>(SwitchButton::Left) == Button_Left && static_cast<u32>(SwitchButton::ZL) == Button_ZL);

    }

    void Switch2ProController::Update(const InputReport &report) {
        m_buttons = SwitchButtons(report.buttons & ButtonsMask);

        const Stick left = NormalizeStick(report.left, m_left_calibration), right = NormalizeStick(report.right, m_right_calibration);
        m_left_stick.SetValuesFrom(static_cast<s16>(left.x), static_cast<s16>(left.y));
        m_right_stick.SetValuesFrom(static_cast<s16>(right.x), static_cast<s16>(right.y));

        if (m_enable_motion && report.has_motion) {
            this->MapMotion(report);
        }

        u8 buffer[0x200];
        const size_t size = this->FillInputReport(buffer, sizeof(buffer));
        this->ModifyInputReport(buffer, size);
        bluetooth::hid::report::WriteHidDataReport(m_address, buffer, size);
    }

    void Switch2ProController::MapMotion(const InputReport &report) {
        /* Only used for the offset of the gyroscope here, so the time doesn't matter. */
        const auto sample = m_motion.Update(report.accel, report.gyro, 0);

        /* From x right, y forward to x forward, y left. What a Pro Controller reports at rest is the force that is holding it up. */
        const auto &a = sample.acceleration, &g = sample.angular_velocity;
        constexpr float DegreesPerTurn = 360.0f;
        m_sixaxis_processor.Update({ .x = -a[1], .y = a[0], .z = -a[2] }, { .x = g[1] * DegreesPerTurn, .y = -g[0] * DegreesPerTurn, .z = g[2] * DegreesPerTurn });
    }

    Result Switch2ProController::HandleOutputDataReport(const u8 *report_buffer, size_t size) {
        R_UNLESS(size >= sizeof(SwitchHidBasicOutputReport), svc::ResultInvalidSize());

        const auto report = reinterpret_cast<const SwitchHidBasicOutputReport *>(report_buffer);
        switch (report->report_id) {
            /* These all begin the same way. */
            case SwitchHidReportId::CommandOutputReport:
            case SwitchHidReportId::McuUpdateOutputReport:
            case SwitchHidReportId::BasicOutputReport:
            case SwitchHidReportId::McuOutputReport:
            case SwitchHidReportId::AttachmentOutputReport:
                this->HandleMotorData(&report->motor_data);
                break;
            default:
                break;
        }

        if (report->report_id == SwitchHidReportId::CommandOutputReport && size > sizeof(SwitchHidBasicOutputReport) && m_logged_reports < 40) {
            ++m_logged_reports;
            switch2::log::WriteHex("system command", report_buffer + sizeof(SwitchHidBasicOutputReport), std::min<size_t>(size - sizeof(SwitchHidBasicOutputReport), 8));
        }

        R_RETURN(EmulatedSwitchController::HandleOutputDataReport(report_buffer, size));
    }

    /* The usual way only passes on the first of up to three steps. This controller can do all of them. */
    void Switch2ProController::HandleMotorData(const SwitchEncodedMotorData *motor_data) {
        if (!m_vibration_processor.GetEnabled()) {
            return;
        }

        const s64 now = os::GetSystemTick().ToTimeSpan().GetMilliSeconds();
        const SwitchEncodedVibrationSamples *encoded[] = { &motor_data->left_motor, &motor_data->right_motor };
        bool waiting = false;
        for (size_t motor = 0; motor < util::size(encoded); ++motor) {
            SwitchVibrationSamples decoded = {};
            m_decoders[motor].DecodeSamples(encoded[motor], &decoded);
            for (size_t i = 0; i < decoded.count; ++i) {
                const auto &sample = decoded.samples[i];
                const Vibration vibration = MakeVibration(sample.low_band_amp, sample.low_band_freq, sample.high_band_amp, sample.high_band_freq);
                switch2::RecordVibration(motor, vibration);

                std::scoped_lock lk(m_vibration_lock);
                m_motors[motor].Push(vibration, now);
                waiting = waiting || m_motors[motor].GetCount() > 0;
            }
        }
        if (waiting) {
            switch2::NotifyVibration();
        }
    }

    Result Switch2ProController::SetPlayerLed(SwitchPlayerNumber player_number) {
        AMS_UNUSED(player_number);

        /* The lights blink while the controller doesn't belong to a player yet. Ours are simply on in that case. */
        const u8 pattern = m_player_indicator.GetLedPattern();
        m_lights = pattern != 0 ? pattern : m_player_indicator.GetLedFlashPattern();
        R_SUCCEED();
    }

}
