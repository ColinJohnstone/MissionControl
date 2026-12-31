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
#include <atomic>
#include "emulated_switch_controller.hpp"
#include "switch_hd_rumble_decoder.hpp"
#include "../switch2/switch2_protocol.hpp"
#include "../switch2/switch2_motion.hpp"
#include "../switch2/switch2_vibration.hpp"

namespace ams::controller {

    /*
     * Pro Controller 2. To the system it's a Pro Controller like all the others here, but it doesn't use the HID profile, so there are no HID reports going to or coming from
     * the real one. The connection is looked after by switch2_manager.cpp, which hands us what it receives and picks up what has to be sent.
     */
    class Switch2ProController final : public EmulatedSwitchController {

        public:
            static constexpr HardwareID Id = { 0x057e, switch2::protocol::ProductIdProController2 };

        public:
            Switch2ProController(bluetooth::Address address, const switch2::protocol::StickCalibration &left, const switch2::protocol::StickCalibration &right)
            : EmulatedSwitchController(address, Id), m_left_calibration(left), m_right_calibration(right) { }

            /* Called for every report from the controller. */
            void Update(const switch2::protocol::InputReport &report);

            Result HandleOutputDataReport(const u8 *report_buffer, size_t size) override;

            /* What the system wants the motors and lights to do. The queues have to be used with the lock held. */
            os::SdkMutex &GetVibrationLock() { return m_vibration_lock; }
            switch2::vibration::Queue *GetMotors() { return m_motors; }
            u8 GetLights() const { return m_lights; }

        protected:
            Result SetPlayerLed(SwitchPlayerNumber player_number) override;

        private:
            void MapMotion(const switch2::protocol::InputReport &report);
            void HandleMotorData(const SwitchEncodedMotorData *motor_data);

        private:
            switch2::protocol::StickCalibration m_left_calibration, m_right_calibration;
            switch2::motion::Tracker m_motion;

            os::SdkMutex m_vibration_lock;
            SwitchHdRumbleDecoder m_decoders[2];
            switch2::vibration::Queue m_motors[2];
            std::atomic<u8> m_lights = 0;

            u32 m_logged_reports = 0;
    };

}
