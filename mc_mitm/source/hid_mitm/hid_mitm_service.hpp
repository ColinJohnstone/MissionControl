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

/* Listens in on the vibration that games ask for, since the system has no way of passing it on to virtual controllers. These requests are forwarded unchanged. */
/* Also gives games a copy of the memory with the state of the controllers, see hid_shared_memory_copy.hpp. */

namespace ams::mitm::hid {

    struct VibrationValue {
        float amp_low, freq_low, amp_high, freq_high;
    };
    static_assert(sizeof(VibrationValue) == sizeof(::HidVibrationValue));

}

#define AMS_HID_APPLET_RESOURCE_INTERFACE_INFO(C, H)                                                           \
    AMS_SF_METHOD_INFO(C, H, 0, Result, GetSharedMemoryHandle, (sf::OutCopyHandle out_handle), (out_handle))  \

AMS_SF_DEFINE_INTERFACE(ams::mitm::hid, IAppletResource, AMS_HID_APPLET_RESOURCE_INTERFACE_INFO, 0x7E1C3A56)

#define AMS_HID_MITM_INTERFACE_INFO(C, H)                                                                                                                                                                                          \
    AMS_SF_METHOD_INFO(C, H, 0,   Result, CreateAppletResource, (sf::Out<sf::SharedPointer<ams::mitm::hid::IAppletResource>> out, const sf::ClientAppletResourceUserId &aruid), (out, aruid)) \
    AMS_SF_METHOD_INFO(C, H, 66,  Result, StartSixAxisSensor,  (u32 handle, const sf::ClientAppletResourceUserId &aruid), (handle, aruid)) \
    AMS_SF_METHOD_INFO(C, H, 201, Result, SendVibrationValue,  (u32 handle, ams::mitm::hid::VibrationValue value, const sf::ClientAppletResourceUserId &aruid),                        (handle, value, aruid))    \
    AMS_SF_METHOD_INFO(C, H, 206, Result, SendVibrationValues, (u64 aruid, const sf::InPointerArray<u32> &handles, const sf::InPointerArray<ams::mitm::hid::VibrationValue> &values),  (aruid, handles, values))  \

AMS_SF_DEFINE_MITM_INTERFACE(ams::mitm::hid, IHidMitmInterface, AMS_HID_MITM_INTERFACE_INFO, 0x5A2B7C91)

namespace ams::mitm::hid {

    class AppletResource {
        private:
            std::shared_ptr<::Service> m_parent;    /* keeps the session of the service below alive */
            ::Service m_forward_service;
            u32 m_copy_id;
        public:
            AppletResource(std::shared_ptr<::Service> parent, const ::Service &service, u32 copy_id) : m_parent(std::move(parent)), m_forward_service(service), m_copy_id(copy_id) { }
            ~AppletResource();

            Result GetSharedMemoryHandle(sf::OutCopyHandle out_handle);
    };
    static_assert(IsIAppletResource<AppletResource>);

    class HidMitmService : public sf::MitmServiceImplBase {

        public:
            using MitmServiceImplBase::MitmServiceImplBase;
            ~HidMitmService();

        public:
            static bool ShouldMitm(const sm::MitmProcessInfo &client_info) {
                return ncm::IsApplicationId(client_info.program_id);
            }

        public:
            Result CreateAppletResource(sf::Out<sf::SharedPointer<IAppletResource>> out, const sf::ClientAppletResourceUserId &aruid);
            Result StartSixAxisSensor(u32 handle, const sf::ClientAppletResourceUserId &aruid);
            Result SendVibrationValue(u32 handle, VibrationValue value, const sf::ClientAppletResourceUserId &aruid);
            Result SendVibrationValues(u64 aruid, const sf::InPointerArray<u32> &handles, const sf::InPointerArray<VibrationValue> &values);
    };
    static_assert(IsIHidMitmInterface<HidMitmService>);

}
