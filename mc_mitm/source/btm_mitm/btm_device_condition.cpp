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
#include "btm_device_condition.hpp"

namespace ams::mitm::btm::condition {

    namespace {

        constexpr s32 ThreadPriority = 9;
        constexpr size_t ThreadStackSize = 0x1000;
        alignas(os::ThreadStackAlignment) constinit u8 g_thread_stack[ThreadStackSize];
        constinit os::ThreadType g_thread;

        constinit os::SdkMutex g_lock;
        constinit std::atomic<bool> g_available = false;
        os::SystemEvent g_system_event;
        os::SystemEvent g_system_event_fwd(os::EventClearMode_AutoClear, true);

        void ThreadFunction(void *) {
            for (;;) {
                g_system_event.Wait();
                g_system_event_fwd.Signal();
            }
        }

    }

    os::NativeHandle Open(os::NativeHandle handle) {
        std::scoped_lock lk(g_lock);

        if (!g_available) {
            /* Without the thread the system would never hear of any controller, so there's no way around it. */
            R_ABORT_UNLESS(os::CreateThread(&g_thread, ThreadFunction, nullptr, g_thread_stack, ThreadStackSize, ThreadPriority));
            os::SetThreadNamePointer(&g_thread, "mc::BtmConditionThread");

            g_system_event.AttachReadableHandle(handle, true, os::EventClearMode_AutoClear);
            os::StartThread(&g_thread);
            g_available = true;
        } else {
            /* There's just the one client, which only asks again if it was restarted. */
            os::CloseNativeHandle(handle);
        }

        return g_system_event_fwd.GetReadableHandle();
    }

    void NotifyChange() {
        g_system_event_fwd.Signal();
    }

    bool IsAvailable() {
        return g_available;
    }

}
