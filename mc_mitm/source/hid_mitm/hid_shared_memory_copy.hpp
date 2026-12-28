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
#include "../switch2/switch2_motion.hpp"

/* Games read controllers straight from memory that the hid service shares with them. The service doesn't pass on the motion of virtual controllers, */
/* and nobody but the service can write to that memory, so games are given a copy of it instead, to which the motion is added. */

namespace ams::mitm::hid {

    enum class Sensor { FullKey, JoyLeft, JoyRight };

    class SharedMemoryCopy {
        private:
            static constexpr size_t MaxPads = 10, SensorLifoCount = 6;
            static constexpr s64 OwnedMs = 1'000, VisibleMs = 100;

            const ::HidSharedMemory *m_real = nullptr;
            ::HidSharedMemory *m_copy = nullptr;

            s64 m_owned_until[MaxPads][SensorLifoCount] = {};   /* lists that are filled by us */
            u64 m_activity[MaxPads] = {};
            s64 m_active_until[MaxPads] = {};
        private:
            void CopyPad(size_t index, bool everything, s64 now);
        public:
            void SetCopy(::HidSharedMemory *copy) { m_copy = copy; }
            void SetReal(const ::HidSharedMemory *real);
            bool IsActive() const { return m_real != nullptr && m_copy != nullptr; }

            /* Lists that didn't change are skipped unless everything is asked for. */
            void Update(bool everything, s64 now);

            /* Returns false if the game doesn't see this controller at the moment. */
            bool AddMotion(size_t player, Sensor sensor, const switch2::motion::Sample &sample, s64 now);

            /* What the system itself tells the game about the motion of a controller. Returns the number of readings. */
            u64 GetSystemMotion(size_t player, Sensor sensor, ::HidSixAxisSensorState *out) const;
    };

}
