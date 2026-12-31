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
#include "btm_mitm_service.hpp"
#include "btm_shim.h"
#include "btm_device_condition.hpp"
#include "../controllers/controller_management.hpp"
#include "../switch2/switch2_log.hpp"
#include "../switch2/switch2_manager.hpp"

namespace ams::mitm::btm {

    namespace {

        void RenameConnectedDevices(BtmDeviceConditionLegacy *devices, size_t count) {
            for (unsigned int i = 0; i < count; ++i) {
                auto device = &devices[i];
                if ((device->profile == BtmProfile_Hid) && !controller::IsOfficialSwitchControllerName(device->name)) {
                    std::strncpy(device->name, controller::LicensedProControllerName, sizeof(device->name) - 1);
                }
            }
        }

        /* Adds the controllers btm doesn't know about. */
        template<typename Condition>
        s32 AppendVirtualDevices(BtmProfile profile, Condition *devices, size_t max, s32 total) {
            if ((profile != BtmProfile_Hid) && (profile != BtmProfile_None)) {
                return total;
            }

            bluetooth::Address addresses[8];
            const size_t count = controller::GetVirtualDevices(addresses, util::size(addresses));
            for (size_t i = 0; i < count && static_cast<size_t>(total) < max; ++i, ++total) {
                auto device = &devices[total];
                std::memset(device, 0, sizeof(*device));
                device->address = addresses[i];
                device->profile = BtmProfile_Hid;
                device->profile_condition.hid.vid = controller::SwitchDevices::ProController.vendor_id;
                device->profile_condition.hid.pid = controller::SwitchDevices::ProController.product_id;
                std::strncpy(device->name, controller::LicensedProControllerName, sizeof(device->name) - 1);
            }

            static constinit u32 s_logged = 0;
            if (count > 0 && s_logged < 20) {
                ++s_logged;
                switch2::log::Write("the system asked for its controllers and got %d, %zu of them ours", total, count);
            }
            return total;
        }

    }

    Result BtmMitmService::AcquireDeviceConditionEvent(sf::Out<bool> out, sf::OutCopyHandle out_handle) {
        R_UNLESS(switch2::IsNativeModeEnabled(), sm::mitm::ResultShouldForwardToSession());

        os::NativeHandle handle = os::InvalidNativeHandle;
        R_TRY(btmAcquireDeviceConditionEventFwd(m_forward_service.get(), out.GetPointer(), &handle));

        out_handle.SetValue(condition::Open(handle), false);
        R_SUCCEED();
    }

    /* btm couldn't do anything with requests for our own devices. */

    Result BtmMitmService::SetBurstMode(ams::bluetooth::Address address, bool enable) {
        AMS_UNUSED(enable);
        R_UNLESS(controller::IsVirtualDevice(address), sm::mitm::ResultShouldForwardToSession());
        R_SUCCEED();
    }

    Result BtmMitmService::SetSlotMode(const ams::btm::DeviceSlotModeList &list) {
        BtmDeviceSlotModeList others = {};
        const u32 count = std::min<u32>(list.slot_mode_list.device_count, util::size(others.devices));
        for (u32 i = 0; i < count; ++i) {
            const auto &device = list.slot_mode_list.devices[i];
            if (!controller::IsVirtualDevice(device.addr)) {
                others.devices[others.device_count++] = device;
            }
        }

        R_UNLESS(others.device_count != count, sm::mitm::ResultShouldForwardToSession());
        R_SUCCEED_IF(others.device_count == 0);
        R_RETURN(btmSetSlotModeFwd(m_forward_service.get(), &others));
    }

    Result BtmMitmService::HidDisconnect(ams::bluetooth::Address address) {
        R_UNLESS(controller::IsVirtualDevice(address), sm::mitm::ResultShouldForwardToSession());
        switch2::RequestDisconnect(address);
        R_SUCCEED();
    }

    Result BtmMitmService::HidSetRetransmissionMode(ams::bluetooth::Address address, const ams::btm::ZeroRetransmissionList &list) {
        AMS_UNUSED(list);
        R_UNLESS(controller::IsVirtualDevice(address), sm::mitm::ResultShouldForwardToSession());
        R_SUCCEED();
    }

    Result BtmMitmService::GetDeviceCondition(ams::btm::Profile profile, const sf::OutArray<ams::btm::DeviceCondition> &out, sf::Out<s32> total_out) {
        auto device_condition = reinterpret_cast<BtmDeviceCondition *>(out.GetPointer());
        R_TRY(btmGetDeviceConditionFwd(m_forward_service.get(), profile, device_condition, out.GetSize(), total_out.GetPointer()));

        for (int i = 0; i < total_out.GetValue(); ++i) {
            auto device = &device_condition[i];
            if ((device->profile == BtmProfile_Hid) && !controller::IsOfficialSwitchControllerName(device->name)) {
                std::strncpy(device->name, controller::LicensedProControllerName, sizeof(device->name) - 1);
            }
        }

        total_out.SetValue(AppendVirtualDevices(profile, device_condition, out.GetSize(), total_out.GetValue()));

        R_SUCCEED();
    }

    Result BtmMitmService::GetDeviceInfo(ams::btm::Profile profile, const sf::OutArray<ams::btm::DeviceInfo> &out, sf::Out<s32> total_out) {
        auto device_info = reinterpret_cast<BtmDeviceInfo *>(out.GetPointer());
        R_TRY(btmGetDeviceInfoFwd(m_forward_service.get(), profile, device_info, out.GetSize(), total_out.GetPointer()));

        for (int i = 0; i < total_out.GetValue(); ++i) {
            auto device = &device_info[i];
            if ((device->profile == BtmProfile_Hid) && !controller::IsOfficialSwitchControllerName(device->name)) {
                std::strncpy(device->name, controller::LicensedProControllerName, sizeof(device->name) - 1);
            }
        }

        R_SUCCEED();
    }

    Result BtmMitmService::GetShortenedDeviceInfo(ams::btm::Profile profile, const sf::OutArray<ams::btm::ShortenedDeviceInfo> &out, sf::Out<s32> total_out) {
        auto device_info = reinterpret_cast<BtmShortenedDeviceInfo *>(out.GetPointer());
        R_TRY(btmGetShortenedDeviceInfoFwd(m_forward_service.get(), profile, device_info, out.GetSize(), total_out.GetPointer()));

        for (int i = 0; i < total_out.GetValue(); ++i) {
            auto device = &device_info[i];
            if ((device->profile == BtmProfile_Hid) && !controller::IsOfficialSwitchControllerName(device->name)) {
                std::strncpy(device->name, controller::LicensedProControllerName, sizeof(device->name) - 1);
            }
        }
        
        R_SUCCEED();
    }

    Result BtmMitmService::GetShortenedDeviceCondition(ams::btm::Profile profile, const sf::OutArray<ams::btm::ShortenedDeviceCondition> &out, sf::Out<s32> total_out) {
        auto device_condition = reinterpret_cast<BtmShortenedDeviceCondition *>(out.GetPointer());
        R_TRY(btmGetShortenedDeviceConditionFwd(m_forward_service.get(), profile, device_condition, out.GetSize(), total_out.GetPointer()));

        for (int i = 0; i < total_out.GetValue(); ++i) {
            auto device = &device_condition[i];
            if ((device->profile == BtmProfile_Hid) && !controller::IsOfficialSwitchControllerName(device->name)) {
                std::strncpy(device->name, controller::LicensedProControllerName, sizeof(device->name) - 1);
            }
        }

        total_out.SetValue(AppendVirtualDevices(profile, device_condition, out.GetSize(), total_out.GetValue()));

        R_SUCCEED();
    }

    /* Deprecated */

    /* 1.0.0 - 5.0.2 */
    Result BtmMitmService::GetDeviceConditionDeprecated1(sf::Out<ams::btm::DeviceConditionListV100> out) {
        auto device_condition_list = reinterpret_cast<BtmDeviceConditionListV100 *>(out.GetPointer());
        R_TRY(btmGetDeviceConditionDeprecated1Fwd(m_forward_service.get(), device_condition_list));
        RenameConnectedDevices(device_condition_list->devices, device_condition_list->device_count);

        R_SUCCEED();
    }

    /* 5.1.0 - 7.0.1 */
    Result BtmMitmService::GetDeviceConditionDeprecated2(sf::Out<ams::btm::DeviceConditionListV510> out) {
        auto device_condition_list = reinterpret_cast<BtmDeviceConditionListV510 *>(out.GetPointer());
        R_TRY(btmGetDeviceConditionDeprecated2Fwd(m_forward_service.get(), device_condition_list));
        RenameConnectedDevices(device_condition_list->devices, device_condition_list->device_count);

        R_SUCCEED();
    }

    /* 8.0.0 - 8.1.1 */
    Result BtmMitmService::GetDeviceConditionDeprecated3(sf::Out<ams::btm::DeviceConditionListV800> out) {
        auto device_condition_list = reinterpret_cast<BtmDeviceConditionListV800 *>(out.GetPointer());
        R_TRY(btmGetDeviceConditionDeprecated3Fwd(m_forward_service.get(), device_condition_list));
        RenameConnectedDevices(device_condition_list->devices, device_condition_list->device_count);

        R_SUCCEED();
    }

    /* 9.0.0 - 12.1.0 */
    Result BtmMitmService::GetDeviceConditionDeprecated4(sf::Out<ams::btm::DeviceConditionListV900> out) {
        auto device_condition_list = reinterpret_cast<BtmDeviceConditionListV900 *>(out.GetPointer());
        R_TRY(btmGetDeviceConditionDeprecated4Fwd(m_forward_service.get(), device_condition_list));
        RenameConnectedDevices(device_condition_list->devices, device_condition_list->device_count);

        R_SUCCEED();
    }

    /* 1.0.0 - 12.1.0 */
    Result BtmMitmService::GetDeviceInfoDeprecated(sf::Out<ams::btm::DeviceInfoList> out) {
        auto device_info_list = reinterpret_cast<BtmDeviceInfoList *>(out.GetPointer());
        R_TRY(btmGetDeviceInfoDeprecatedFwd(m_forward_service.get(), device_info_list));

        for (unsigned int i = 0; i < device_info_list->device_count; ++i) {
            auto device = &device_info_list->devices[i];
            if ((device->profile == BtmProfile_Hid) && !controller::IsOfficialSwitchControllerName(device->name.name)) {
                std::strncpy(device->name.name, controller::LicensedProControllerName, sizeof(device->name) - 1);
            }
        }

        R_SUCCEED();
    }

}
