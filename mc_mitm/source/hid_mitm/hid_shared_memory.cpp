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
#include "hid_shared_memory.hpp"
#include "../switch2/switch2_log.hpp"

namespace ams::mitm::hid::shared_memory {

    namespace {

        namespace log = switch2::log;

        constexpr s64 IntervalMs      = 1;
        constexpr s64 EverythingMs    = 20;
        constexpr size_t MaxSessions  = 4;

        constexpr s32 ThreadPriority = -8;
        constexpr size_t ThreadStackSize = 0x1000;
        alignas(os::ThreadStackAlignment) constinit u8 g_thread_stack[ThreadStackSize];
        constinit os::ThreadType g_thread;
        os::Event g_opened_event(os::EventClearMode_AutoClear);

        struct Session {
            u32 id;
            ::SharedMemory memory;
        };

        constinit os::SdkMutex g_lock;
        constinit ::SharedMemory g_copy_memory = {};
        constinit bool g_available = false;
        constinit Session g_sessions[MaxSessions] = {};
        constinit u32 g_next_id = 1;
        constinit SharedMemoryCopy g_copy = {};

        /* For the log. */
        constinit u32 g_added = 0, g_not_visible = 0;
        constinit size_t g_last_player = 0;
        constinit Sensor g_last_sensor = Sensor::FullKey;
        constinit switch2::motion::Sample g_last_sample = {};

        s64 NowMs() {
            return os::GetSystemTick().ToTimeSpan().GetMilliSeconds();
        }

        /* The latest session counts. A game only has one, but could open another before closing the first. */
        void SelectSession() {
            const Session *latest = nullptr;
            for (const auto &session : g_sessions) {
                if (session.id != 0 && (latest == nullptr || session.id > latest->id)) {
                    latest = std::addressof(session);
                }
            }
            g_copy.SetReal(latest != nullptr ? static_cast<const ::HidSharedMemory *>(shmemGetAddr(const_cast<::SharedMemory *>(std::addressof(latest->memory)))) : nullptr);
        }

        void ThreadFunction(void *) {
            s64 next_everything = 0;
            for (;;) {
                bool active;
                {
                    std::scoped_lock lk(g_lock);
                    active = g_copy.IsActive();
                    if (active) {
                        const s64 now = NowMs();
                        const bool everything = now >= next_everything;
                        if (everything) {
                            next_everything = now + EverythingMs;
                        }
                        g_copy.Update(everything, now);
                    }
                }
                if (active) {
                    os::SleepThread(TimeSpan::FromMilliSeconds(IntervalMs));
                } else {
                    g_opened_event.Wait();
                }
            }
        }

    }

    void Launch() {
        if (const ::Result rc = shmemCreate(std::addressof(g_copy_memory), sizeof(::HidSharedMemory), Perm_Rw, Perm_R); R_FAILED(rc)) {
            log::Write("motion: no memory for the copy: 0x%x", rc);
            return;
        }
        if (const ::Result rc = shmemMap(std::addressof(g_copy_memory)); R_FAILED(rc)) {
            log::Write("motion: copy not mapped: 0x%x", rc);
            shmemClose(std::addressof(g_copy_memory));
            return;
        }
        g_copy.SetCopy(static_cast<::HidSharedMemory *>(shmemGetAddr(std::addressof(g_copy_memory))));

        if (const Result rc = os::CreateThread(&g_thread, ThreadFunction, nullptr, g_thread_stack, ThreadStackSize, ThreadPriority); R_FAILED(rc)) {
            log::Write("motion: no thread: 0x%x", rc.GetValue());
            return;
        }
        os::SetThreadNamePointer(&g_thread, "mc::HidSharedMemoryThread");
        os::StartThread(&g_thread);
        g_available = true;
    }

    bool IsAvailable() {
        return g_available;
    }

    Handle GetCopyHandle() {
        return g_copy_memory.handle;
    }

    u32 Open(Handle handle) {
        ::SharedMemory memory;
        shmemLoadRemote(std::addressof(memory), handle, sizeof(::HidSharedMemory), Perm_R);
        if (const ::Result rc = shmemMap(std::addressof(memory)); R_FAILED(rc)) {
            log::Write("motion: the game's controller memory can't be read: 0x%x", rc);
            shmemClose(std::addressof(memory));
            return 0;
        }

        u32 id = 0;
        {
            std::scoped_lock lk(g_lock);
            for (auto &session : g_sessions) {
                if (session.id == 0) {
                    id = g_next_id++;
                    session = { id, memory };
                    SelectSession();
                    break;
                }
            }
        }
        if (id == 0) {
            shmemClose(std::addressof(memory));
            return 0;
        }
        g_opened_event.Signal();
        return id;
    }

    void Close(u32 id) {
        std::scoped_lock lk(g_lock);
        for (auto &session : g_sessions) {
            if (id != 0 && session.id == id) {
                session.id = 0;
                SelectSession();
                shmemClose(std::addressof(session.memory));
                session.memory = {};
            }
        }
    }

    void AddMotion(size_t player, Sensor sensor, const switch2::motion::Sample &sample) {
        std::scoped_lock lk(g_lock);
        if (!g_copy.IsActive()) {
            return;
        }
        if (g_copy.AddMotion(player, sensor, sample, NowMs())) {
            ++g_added;
            g_last_player = player;
            g_last_sensor = sensor;
            g_last_sample = sample;
        } else {
            ++g_not_visible;
        }
    }

    void LogMotion() {
        std::scoped_lock lk(g_lock);
        if (g_added == 0 && g_not_visible == 0) {
            return;
        }
        ::HidSixAxisSensorState system;
        const u64 count = g_copy.GetSystemMotion(g_last_player, g_last_sensor, std::addressof(system));
        const auto milli = [](float v) { return static_cast<int>(v * 1000); };
        const auto &s = g_last_sample;
        log::Write("motion: %u readings given to the game, %u not. Last one, in 1/1000: player %zu, gravity %d %d %d, turning %d %d %d", g_added, g_not_visible, g_last_player + 1,
            milli(s.acceleration[0]), milli(s.acceleration[1]), milli(s.acceleration[2]), milli(s.angular_velocity[0]), milli(s.angular_velocity[1]), milli(s.angular_velocity[2]));
        log::Write("motion: the system itself has %lu readings, last one: number %lu, gravity %d %d %d, turning %d %d %d, attributes %x", count, system.sampling_number,
            milli(system.acceleration.x), milli(system.acceleration.y), milli(system.acceleration.z), milli(system.angular_velocity.x), milli(system.angular_velocity.y), milli(system.angular_velocity.z), system.attributes);
        g_added = g_not_visible = 0;
    }

}
