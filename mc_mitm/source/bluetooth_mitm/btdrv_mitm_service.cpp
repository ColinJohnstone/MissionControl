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
#include "btdrv_mitm_service.hpp"
#include "btdrv_mitm_flags.hpp"
#include "btdrv_shim.h"
#include "bluetooth/bluetooth_core.hpp"
#include "bluetooth/bluetooth_hid.hpp"
#include "bluetooth/bluetooth_ble.hpp"
#include "../mcmitm_initialization.hpp"
#include "../controllers/controller_management.hpp"
#include "../switch2/switch2_manager.hpp"
#include <switch.h>

namespace ams::mitm::bluetooth {

    Result BtdrvMitmService::InitializeBluetooth(sf::OutCopyHandle out_handle) {
        if (!ams::bluetooth::core::IsInitialized()) {
            // Forward to the real function to obtain the system event handle
            os::NativeHandle handle = os::InvalidNativeHandle;
            R_TRY(btdrvInitializeBluetoothFwd(m_forward_service.get(), &handle));

            // Attach the real system event handle to our own event
            ams::bluetooth::core::GetSystemEvent()->AttachReadableHandle(handle, false, os::EventClearMode_ManualClear);

            // Return our forwarder event handle to the caller instead
            out_handle.SetValue(ams::bluetooth::core::GetForwardEvent()->GetReadableHandle(), false);

            // Initialise the hid report circular buffer
            R_TRY(ams::bluetooth::hid::report::InitializeReportBuffer());

            // Signal that the interface is initialised
            ams::bluetooth::core::SignalInitialized();
        } else {
            out_handle.SetValue(ams::bluetooth::core::GetUserForwardEvent()->GetReadableHandle(), false);
        }

        R_SUCCEED();
    }

    Result BtdrvMitmService::EnableBluetooth() {
        R_TRY(this->FinishBleCommand(2, false, btdrvEnableBluetoothFwd(m_forward_service.get())));
        ams::bluetooth::core::SignalEnabled();

        // Wait until mc.mitm module initialisation has completed before returning
        ams::mitm::WaitInitialized();

        R_SUCCEED();
    }

    Result BtdrvMitmService::DisableBluetooth() {
        R_RETURN(this->FinishBleCommand(3, false, btdrvBleCommandFwd(m_forward_service.get(), 3)));
    }

    // The search for Switch 2 controllers takes turns with the system's own, as they can't run at the same time
    Result BtdrvMitmService::StartInquiry(u32 services, s64 duration) {
        const bool is_btm = m_client_info.program_id == ncm::SystemProgramId::Btm;
        R_SUCCEED_IF(is_btm && switch2::AbsorbStartInquiry(services, duration));

        const Result result = btdrvStartInquiryFwd(m_forward_service.get(), services, duration);
        if (is_btm) {
            switch2::NotifyStartInquiryResult(result);
        }
        R_RETURN(result);
    }

    Result BtdrvMitmService::StopInquiry() {
        R_SUCCEED_IF(m_client_info.program_id == ncm::SystemProgramId::Btm && switch2::AbsorbStopInquiry());
        R_RETURN(btdrvBleCommandFwd(m_forward_service.get(), 9));
    }

    Result BtdrvMitmService::GetEventInfo(sf::Out<ams::bluetooth::EventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(ams::bluetooth::core::GetEventInfo(m_client_info.program_id, out_type.GetPointer(), out_buffer.GetPointer(), out_buffer.GetSize()));
    }

    Result BtdrvMitmService::InitializeHid(sf::OutCopyHandle out_handle, u16 version) {
        if (!ams::bluetooth::hid::IsInitialized()) {
            // Forward to the real function to obtain the system event handle
            os::NativeHandle handle = os::InvalidNativeHandle;
            R_TRY(btdrvInitializeHidFwd(m_forward_service.get(), &handle, version));

            // Attach the real system event handle to our own event
            ams::bluetooth::hid::GetSystemEvent()->AttachReadableHandle(handle, false, os::EventClearMode_ManualClear);

            // Return our forwarder event handle to the caller instead
            out_handle.SetValue(ams::bluetooth::hid::GetForwardEvent()->GetReadableHandle(), false);

            // Signal that the interface is initialised
            ams::bluetooth::hid::SignalInitialized();
        } else {
            out_handle.SetValue(ams::bluetooth::hid::GetUserForwardEvent()->GetReadableHandle(), false);
        }

        R_SUCCEED();
    }

    Result BtdrvMitmService::WriteHidData(ams::bluetooth::Address address, const sf::InPointerBuffer &buffer) {
        auto report = reinterpret_cast<const ams::bluetooth::HidReport *>(buffer.GetPointer());

        if (auto device = controller::LocateHandler(address)) {
            R_TRY(device->HandleOutputDataReport(report->data, report->size));
        } else {
            R_TRY(btdrvWriteHidDataFwd(m_forward_service.get(), address, report));
        }

        R_SUCCEED();
    }

    Result BtdrvMitmService::WriteHidData2(ams::bluetooth::Address address, const sf::InPointerBuffer &buffer) {
        if (auto device = controller::LocateHandler(address)) {
            R_TRY(device->HandleOutputDataReport(buffer.GetPointer(), buffer.GetSize()));
        } else {
            R_TRY(btdrvWriteHidData2Fwd(m_forward_service.get(), address, buffer.GetPointer(), buffer.GetSize()));
        }

        R_SUCCEED();
    }

    Result BtdrvMitmService::GetHidEventInfo(sf::Out<ams::bluetooth::HidEventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(ams::bluetooth::hid::GetEventInfo(out_type.GetPointer(), out_buffer.GetPointer(), out_buffer.GetSize()));
    }

    Result BtdrvMitmService::RegisterHidReportEvent(sf::OutCopyHandle out_handle) {
        if (!ams::bluetooth::hid::report::IsInitialized()) {
            // Forward to the real function to obtain the system event handle
            os::NativeHandle handle = os::InvalidNativeHandle;
            R_TRY(btdrvRegisterHidReportEventFwd(m_forward_service.get(), &handle));
            
            // Attach the real system event handle to our own event
            ams::bluetooth::hid::report::GetSystemEvent()->AttachReadableHandle(handle, false, os::EventClearMode_AutoClear);
            
            // Return our forwarder event handle to the caller instead
            out_handle.SetValue(ams::bluetooth::hid::report::GetForwardEvent()->GetReadableHandle(), false);

            // Signal that the interface is initialised
            ams::bluetooth::hid::report::SignalInitialized();
        } else {
            out_handle.SetValue(ams::bluetooth::hid::report::GetUserForwardEvent()->GetReadableHandle(), false);
        }

        R_SUCCEED();
    }

    Result BtdrvMitmService::GetHidReportEventInfo(sf::OutCopyHandle out_handle) {
        os::NativeHandle handle = os::InvalidNativeHandle;
        R_TRY(btdrvGetHidReportEventInfoFwd(m_forward_service.get(), &handle));
        R_TRY(ams::bluetooth::hid::report::MapRemoteSharedMemory(handle));
        out_handle.SetValue(ams::bluetooth::hid::report::GetFakeSharedMemory()->GetHandle(), false);

        R_SUCCEED();
    }

    Result BtdrvMitmService::InitializeBle(sf::OutCopyHandle out_handle) {
        if (!ams::bluetooth::ble::IsInitialized()) {
            // Forward to the real function to obtain the system event handle
            os::NativeHandle handle = os::InvalidNativeHandle;
            R_TRY(btdrvInitializeBleFwd(m_forward_service.get(), &handle));

            // Attach the real system event handle to our own event
            ams::bluetooth::ble::GetSystemEvent()->AttachReadableHandle(handle, false, os::EventClearMode_ManualClear);

            // Return our forwarder event handle to the caller instead
            out_handle.SetValue(ams::bluetooth::ble::GetForwardEvent()->GetReadableHandle(), false);

            // Signal that the interface is initialised
            ams::bluetooth::ble::SignalInitialized();
        }  else {
            out_handle.SetValue(ams::bluetooth::ble::GetUserForwardEvent()->GetReadableHandle(), false);
        }

        R_SUCCEED();
    }

    // Our own requests come through here as well, only those made by the system are of interest
    bool BtdrvMitmService::AbsorbBleCommand(u32 command, bool flag) {
        return m_client_info.program_id == ncm::SystemProgramId::Btm && switch2::AbsorbSystemCall(command, flag);
    }

    Result BtdrvMitmService::FinishBleCommand(u32 command, bool flag, Result result) {
        if (m_client_info.program_id == ncm::SystemProgramId::Btm) {
            R_RETURN(switch2::HandleSystemCall(command, flag, result));
        }
        R_RETURN(result);
    }

    Result BtdrvMitmService::ForwardBleCommand(u32 command) {
        R_SUCCEED_IF(this->AbsorbBleCommand(command, false));
        R_RETURN(this->FinishBleCommand(command, false, btdrvBleCommandFwd(m_forward_service.get(), command)));
    }

    Result BtdrvMitmService::EnableBle()           { R_RETURN(this->ForwardBleCommand(47)); }
    Result BtdrvMitmService::DisableBle()          { R_RETURN(this->ForwardBleCommand(48)); }
    Result BtdrvMitmService::StartBleScan()        { R_RETURN(this->ForwardBleCommand(55)); }
    Result BtdrvMitmService::StopBleScan()         { R_RETURN(this->ForwardBleCommand(56)); }
    Result BtdrvMitmService::ClearBleScanFilters() { R_RETURN(this->ForwardBleCommand(60)); }

    Result BtdrvMitmService::EnableBleScanFilter(bool enable) {
        R_SUCCEED_IF(this->AbsorbBleCommand(61, enable));
        R_RETURN(this->FinishBleCommand(61, enable, btdrvEnableBleScanFilterFwd(m_forward_service.get(), enable)));
    }

    Result BtdrvMitmService::AddBleScanFilterCondition(const sf::InPointerBuffer &filter) {
        R_RETURN(this->FinishBleCommand(57, false, btdrvBleScanFilterConditionFwd(m_forward_service.get(), 57, filter.GetPointer(), filter.GetSize())));
    }

    Result BtdrvMitmService::DeleteBleScanFilterCondition(const sf::InPointerBuffer &filter) {
        R_RETURN(this->FinishBleCommand(58, false, btdrvBleScanFilterConditionFwd(m_forward_service.get(), 58, filter.GetPointer(), filter.GetSize())));
    }

    Result BtdrvMitmService::DeleteBleScanFilter(u8 index) {
        R_RETURN(this->FinishBleCommand(59, false, btdrvDeleteBleScanFilterFwd(m_forward_service.get(), index)));
    }

    Result BtdrvMitmService::SetBleScanParameter(u16 interval, u16 window) {
        R_RETURN(this->FinishBleCommand(98, false, btdrvSetBleScanParameterFwd(m_forward_service.get(), interval, window)));
    }

    Result BtdrvMitmService::GetBleManagedEventInfo(sf::Out<ams::bluetooth::BleEventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(ams::bluetooth::ble::GetEventInfo(out_type.GetPointer(), out_buffer.GetPointer(), out_buffer.GetSize()));
    }

    /* Deprecated */

    /* 1.0.0 - 3.0.2 */
    Result BtdrvMitmService::RegisterHidReportEventDeprecated(sf::OutCopyHandle out_handle) {
        R_RETURN(this->RegisterHidReportEvent(out_handle));
    }

    /* 1.0.0 - 6.2.0 */
    Result _GetHidReportEventInfoDeprecated(sf::Out<ams::bluetooth::HidEventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(ams::bluetooth::hid::report::GetEventInfo(out_type.GetPointer(), out_buffer.GetPointer(), out_buffer.GetSize()));
    }

    /* 1.0.0 - 3.0.2 */
    Result BtdrvMitmService::GetHidReportEventInfoDeprecated1(sf::Out<ams::bluetooth::HidEventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(_GetHidReportEventInfoDeprecated(out_type, out_buffer));
    }

    /* 4.0.0 - 6.2.0 */
    Result BtdrvMitmService::GetHidReportEventInfoDeprecated2(sf::Out<ams::bluetooth::HidEventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(_GetHidReportEventInfoDeprecated(out_type, out_buffer));
    }

    /* 5.0.0 - 5.0.2 */
    Result BtdrvMitmService::GetBleManagedEventInfoDeprecated(sf::Out<ams::bluetooth::BleEventType> out_type, const sf::OutPointerBuffer &out_buffer) {
        R_RETURN(this->GetBleManagedEventInfo(out_type, out_buffer));
    }

    /* Extensions */

    Result BtdrvMitmService::GetRealSharedMemory(sf::OutCopyHandle out_handle) {
        out_handle.SetValue(ams::bluetooth::hid::report::GetRealSharedMemory()->GetHandle(), false);
        R_SUCCEED();
    }

    Result BtdrvMitmService::GetFakeSharedMemory(sf::OutCopyHandle out_handle) {
        out_handle.SetValue(ams::bluetooth::hid::report::GetFakeSharedMemory()->GetHandle(), false);
        R_SUCCEED();
    }

    void BtdrvMitmService::RedirectCoreEvents(bool redirect) {
        g_redirect_core_events = redirect;
    }

    void BtdrvMitmService::RedirectHidEvents(bool redirect) {
        g_redirect_hid_events = redirect;
    }

    void BtdrvMitmService::RedirectHidReportEvents(bool redirect) {
        g_redirect_hid_report_events = redirect;
    }

    void BtdrvMitmService::RedirectBleEvents(bool redirect) {
        g_redirect_ble_events = redirect;
    }

    void BtdrvMitmService::ForwardHidReportEvent() {
        ams::bluetooth::hid::report::ForwardHidReportEvent();
    }

    void BtdrvMitmService::ConsumeHidReportEvent() {
        ams::bluetooth::hid::report::ConsumeHidReportEvent();
    }

}
