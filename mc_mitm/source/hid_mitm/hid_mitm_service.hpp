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
#include <switch.h>
#include <stratosphere.hpp>

/* Listens in on the vibration that games ask for, since the system has no way of passing it on to virtual controllers. */
/* Every request is forwarded to the real service unchanged. */

namespace ams::mitm::hid {

    struct VibrationValue {
        float amp_low, freq_low, amp_high, freq_high;
    };
    static_assert(sizeof(VibrationValue) == sizeof(::HidVibrationValue));

}

#define AMS_HID_MITM_INTERFACE_INFO(C, H)                                                                                                                                                                                          \
    AMS_SF_METHOD_INFO(C, H, 201, Result, SendVibrationValue,  (u32 handle, ams::mitm::hid::VibrationValue value, const sf::ClientAppletResourceUserId &aruid),                        (handle, value, aruid))    \
    AMS_SF_METHOD_INFO(C, H, 206, Result, SendVibrationValues, (u64 aruid, const sf::InPointerArray<u32> &handles, const sf::InPointerArray<ams::mitm::hid::VibrationValue> &values),  (aruid, handles, values))  \

AMS_SF_DEFINE_MITM_INTERFACE(ams::mitm::hid, IHidMitmInterface, AMS_HID_MITM_INTERFACE_INFO, 0x5A2B7C91)

namespace ams::mitm::hid {

    class HidMitmService : public sf::MitmServiceImplBase {

        public:
            using MitmServiceImplBase::MitmServiceImplBase;
            ~HidMitmService();

        public:
            static bool ShouldMitm(const sm::MitmProcessInfo &client_info) {
                return ncm::IsApplicationId(client_info.program_id);
            }

        public:
            Result SendVibrationValue(u32 handle, VibrationValue value, const sf::ClientAppletResourceUserId &aruid);
            Result SendVibrationValues(u64 aruid, const sf::InPointerArray<u32> &handles, const sf::InPointerArray<VibrationValue> &values);
    };
    static_assert(IsIHidMitmInterface<HidMitmService>);

}
