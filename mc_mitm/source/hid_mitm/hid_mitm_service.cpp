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
#include "hid_mitm_service.hpp"
#include "hid_shared_memory.hpp"
#include "../switch2/switch2_log.hpp"
#include "../switch2/switch2_manager.hpp"

namespace ams::mitm::hid {

    namespace {

        constinit u32 g_logged_requests = 0;

        ::Result GetForwardHandle(::Service *service, Handle *out) {
            return serviceDispatch(service, 0,
                .out_handle_attrs = { SfOutHandleAttr_HipcCopy },
                .out_handles      = out,
            );
        }

    }

    AppletResource::~AppletResource() {
        shared_memory::Close(m_copy_id);
        serviceClose(std::addressof(m_forward_service));
    }

    Result AppletResource::GetSharedMemoryHandle(sf::OutCopyHandle out_handle) {
        if (m_copy_id != 0) {
            out_handle.SetValue(shared_memory::GetCopyHandle(), false);
            R_SUCCEED();
        }
        Handle handle;
        R_TRY(GetForwardHandle(std::addressof(m_forward_service), std::addressof(handle)));
        out_handle.SetValue(handle, true);
        R_SUCCEED();
    }

    HidMitmService::~HidMitmService() {
        /* The game was closed. */
        switch2::StopVibration();
    }

    Result HidMitmService::CreateAppletResource(sf::Out<sf::SharedPointer<IAppletResource>> out, const sf::ClientAppletResourceUserId &aruid) {
        /* Stay out of the way for anyone who doesn't have such a controller. */
        R_UNLESS(shared_memory::IsAvailable() && switch2::IsMotionWanted(), sm::mitm::ResultShouldForwardToSession());

        const u64 aruid_value = aruid.GetValue().value;
        ::Service service;
        R_TRY(serviceMitmDispatchIn(m_forward_service.get(), 0, aruid_value,
            .in_send_pid     = true,
            .out_num_objects = 1,
            .out_objects     = std::addressof(service),
            .override_pid    = m_client_info.process_id.value,
        ));

        g_logged_requests = 0;

        u32 copy_id = 0;
        Handle handle = INVALID_HANDLE;
        if (const ::Result rc = GetForwardHandle(std::addressof(service), std::addressof(handle)); R_SUCCEEDED(rc)) {
            copy_id = shared_memory::Open(handle);
        } else {
            switch2::log::Write("motion: no controller memory: 0x%x", rc);
        }
        switch2::log::Write("motion: game %016lx started, %s", m_client_info.program_id.value, copy_id != 0 ? "it gets the copy" : "it gets the original");

        const sf::cmif::DomainObjectId target_object_id{serviceGetObjectId(std::addressof(service))};
        out.SetValue(sf::CreateSharedObjectEmplaced<IAppletResource, AppletResource>(m_forward_service, service, copy_id), target_object_id);
        R_SUCCEED();
    }

    Result HidMitmService::StartSixAxisSensor(u32 handle, const sf::ClientAppletResourceUserId &aruid) {
        AMS_UNUSED(aruid);
        /* Some games ask for every controller there could be. */
        if (g_logged_requests < 12) {
            ++g_logged_requests;
            switch2::log::Write("motion: the game wants the motion of controller %x", handle);
        }
        R_THROW(sm::mitm::ResultShouldForwardToSession());
    }

    Result HidMitmService::SendVibrationValue(u32 handle, VibrationValue value, const sf::ClientAppletResourceUserId &aruid) {
        AMS_UNUSED(aruid);
        switch2::SetVibration(handle, value.amp_low, value.freq_low, value.amp_high, value.freq_high);
        switch2::NotifyVibration();
        R_THROW(sm::mitm::ResultShouldForwardToSession());
    }

    Result HidMitmService::SendVibrationValues(u64 aruid, const sf::InPointerArray<u32> &handles, const sf::InPointerArray<VibrationValue> &values) {
        AMS_UNUSED(aruid);
        for (size_t i = 0; i < std::min(handles.GetSize(), values.GetSize()); ++i) {
            switch2::SetVibration(handles[i], values[i].amp_low, values[i].freq_low, values[i].amp_high, values[i].freq_high);
        }
        switch2::NotifyVibration();
        R_THROW(sm::mitm::ResultShouldForwardToSession());
    }

}
