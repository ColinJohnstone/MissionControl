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
#include "hid_shared_memory_copy.hpp"
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstring>
#include <iterator>

namespace ams::mitm::hid {

    namespace {

        using Header = ::HidCommonLifoHeader;
        using State  = ::HidNpadInternalState;

        constexpr size_t PadsOffset      = offsetof(::HidSharedMemory, npad), PadSize = sizeof(::HidNpadSharedMemoryEntry);
        constexpr size_t ButtonsOffset   = offsetof(State, full_key_lifo);
        constexpr size_t SensorsOffset   = offsetof(State, full_key_six_axis_sensor_lifo);
        constexpr size_t PropertyOffset  = offsetof(State, device_type);
        constexpr size_t TriggerOffset   = offsetof(State, gc_trigger_lifo);
        constexpr size_t RemainderOffset = offsetof(State, lark_type_l_and_main);
        constexpr size_t ButtonLifoCount = (SensorsOffset - ButtonsOffset) / sizeof(::HidNpadCommonLifo);
        static_assert(sizeof(::HidSharedMemory) == 0x40000 && sizeof(Header) == 0x20);
        static_assert(ButtonLifoCount == 7 && SensorsOffset + 6 * sizeof(::HidNpadSixAxisSensorLifo) == PropertyOffset);

        /* What comes before and after the controllers. All of these begin with the header of a list. */
        constexpr size_t OtherSections[] = {
            offsetof(::HidSharedMemory, debug_pad), offsetof(::HidSharedMemory, touchscreen), offsetof(::HidSharedMemory, mouse), offsetof(::HidSharedMemory, keyboard),
            offsetof(::HidSharedMemory, digitizer), offsetof(::HidSharedMemory, home_button), offsetof(::HidSharedMemory, sleep_button), offsetof(::HidSharedMemory, capture_button),
        };
        constexpr size_t OtherSectionsEnd = offsetof(::HidSharedMemory, input_detector);
        constexpr size_t GestureOffset    = offsetof(::HidSharedMemory, gesture), GestureEnd = offsetof(::HidSharedMemory, console_six_axis_sensor);

        const u8 *At(const void *base, size_t offset) { return static_cast<const u8 *>(base) + offset; }
        u8 *At(void *base, size_t offset) { return static_cast<u8 *>(base) + offset; }

        Header ReadHeader(const void *lifo) {
            const volatile Header *header = static_cast<const volatile Header *>(lifo);
            return { header->unused, header->buffer_count, header->tail, header->count };
        }

        void WriteHeader(void *lifo, const Header &value) {
            volatile Header *header = static_cast<volatile Header *>(lifo);
            header->unused       = value.unused;
            header->buffer_count = value.buffer_count;
            header->tail         = value.tail;
            header->count        = value.count;
        }

        /* The header says which entry is the latest. It's read first and written last, so that it never refers to an entry that isn't there yet. */
        void CopyLifo(void *dst, const void *src, size_t size, bool everything) {
            const Header header = ReadHeader(src);
            if (!everything) {
                const Header known = ReadHeader(dst);
                if (known.tail == header.tail && known.count == header.count) {
                    return;
                }
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            std::memcpy(At(dst, sizeof(Header)), At(src, sizeof(Header)), size - sizeof(Header));
            std::atomic_thread_fence(std::memory_order_release);
            WriteHeader(dst, header);
        }

        size_t GetSensorLifos(Sensor sensor, size_t out[2]) {
            /* In the order they have in memory: full key, handheld, left and right of a pair, single left, single right. */
            switch (sensor) {
                case Sensor::JoyLeft:  out[0] = 2; out[1] = 4; return 2;
                case Sensor::JoyRight: out[0] = 3; out[1] = 5; return 2;
                default:               out[0] = 0; return 1;
            }
        }

    }

    void SharedMemoryCopy::SetReal(const ::HidSharedMemory *real) {
        m_real = real;
        std::memset(m_owned_until,  0, sizeof(m_owned_until));
        std::memset(m_activity,     0, sizeof(m_activity));
        std::memset(m_active_until, 0, sizeof(m_active_until));
        if (this->IsActive()) {
            this->Update(true, 0);
        }
    }

    void SharedMemoryCopy::CopyPad(size_t index, bool everything, s64 now) {
        const u8 *src = At(m_real, PadsOffset + index * PadSize);
        u8 *dst       = At(m_copy, PadsOffset + index * PadSize);

        /* A controller that the game can see gets new entries all the time. */
        u64 activity = 0;
        for (size_t i = 0; i < ButtonLifoCount; ++i) {
            const size_t offset = ButtonsOffset + i * sizeof(::HidNpadCommonLifo);
            activity = activity * 32 + ReadHeader(src + offset).tail;
            CopyLifo(dst + offset, src + offset, sizeof(::HidNpadCommonLifo), everything);
        }
        if (activity != m_activity[index]) {
            m_activity[index]     = activity;
            m_active_until[index] = now + VisibleMs;
        }

        for (size_t i = 0; i < SensorLifoCount; ++i) {
            if (now >= m_owned_until[index][i]) {
                const size_t offset = SensorsOffset + i * sizeof(::HidNpadSixAxisSensorLifo);
                CopyLifo(dst + offset, src + offset, sizeof(::HidNpadSixAxisSensorLifo), everything || m_owned_until[index][i] != 0);
                m_owned_until[index][i] = 0;
            }
        }
        CopyLifo(dst + TriggerOffset, src + TriggerOffset, sizeof(::HidNpadGcTriggerLifo), everything);

        std::memcpy(dst, src, ButtonsOffset);
        std::memcpy(dst + PropertyOffset, src + PropertyOffset, TriggerOffset - PropertyOffset);
        if (everything) {
            std::memcpy(dst + RemainderOffset, src + RemainderOffset, PadSize - RemainderOffset);
        }
    }

    void SharedMemoryCopy::Update(bool everything, s64 now) {
        for (size_t i = 0; i < MaxPads; ++i) {
            this->CopyPad(i, everything, now);
        }
        for (size_t i = 0; i < std::size(OtherSections); ++i) {
            const size_t offset = OtherSections[i], end = i + 1 < std::size(OtherSections) ? OtherSections[i + 1] : OtherSectionsEnd;
            CopyLifo(At(m_copy, offset), At(m_real, offset), end - offset, everything);
        }
        CopyLifo(At(m_copy, GestureOffset), At(m_real, GestureOffset), GestureEnd - GestureOffset, everything);
        for (size_t i = 0; i < std::size(m_real->input_detector.entries); ++i) {
            CopyLifo(&m_copy->input_detector.entries[i], &m_real->input_detector.entries[i], sizeof(m_real->input_detector.entries[i]), everything);
        }
        std::memcpy(At(m_copy, GestureEnd), At(m_real, GestureEnd), sizeof(::HidConsoleSixAxisSensor));
        if (everything) {
            std::memcpy(At(m_copy, offsetof(::HidSharedMemory, unique_pad)), At(m_real, offsetof(::HidSharedMemory, unique_pad)), PadsOffset - offsetof(::HidSharedMemory, unique_pad));
            constexpr size_t End = GestureEnd + sizeof(::HidConsoleSixAxisSensor);
            std::memcpy(At(m_copy, End), At(m_real, End), sizeof(::HidSharedMemory) - End);
        }
    }

    bool SharedMemoryCopy::AddMotion(size_t player, Sensor sensor, const switch2::motion::Sample &sample, s64 now) {
        if (!this->IsActive() || player >= MaxPads || now >= m_active_until[player] || m_real->npad.entries[player].internal_state.style_set == 0) {
            return false;
        }

        size_t lifos[2];
        const size_t count = GetSensorLifos(sensor, lifos);
        for (size_t i = 0; i < count; ++i) {
            auto *lifo    = reinterpret_cast<::HidNpadSixAxisSensorLifo *>(At(m_copy, PadsOffset + player * PadSize + SensorsOffset + lifos[i] * sizeof(::HidNpadSixAxisSensorLifo)));
            s64 &owned    = m_owned_until[player][lifos[i]];
            Header header = ReadHeader(lifo);

            constexpr size_t Capacity = std::size(::HidNpadSixAxisSensorLifo{}.storage);
            const size_t previous = std::min<size_t>(header.tail, Capacity - 1), next = (previous + 1) % Capacity;
            const u64 number = lifo->storage[previous].sampling_number + 1;
            if (owned == 0) {
                /* The numbers go on from where the system left off, but its entries are not worth keeping. */
                header.count = 0;
            }
            owned = now + OwnedMs;

            auto &entry = lifo->storage[next];
            entry.sampling_number = number;
            std::atomic_thread_fence(std::memory_order_release);
            entry.state.delta_time       = sample.delta_ns;
            entry.state.sampling_number  = number;
            entry.state.acceleration     = { sample.acceleration[0], sample.acceleration[1], sample.acceleration[2] };
            entry.state.angular_velocity = { sample.angular_velocity[0], sample.angular_velocity[1], sample.angular_velocity[2] };
            entry.state.angle            = { sample.angle[0], sample.angle[1], sample.angle[2] };
            std::memcpy(entry.state.direction.direction, sample.direction, sizeof(sample.direction));
            entry.state.attributes       = HidSixAxisSensorAttribute_IsConnected;
            entry.state.reserved         = 0;
            std::atomic_thread_fence(std::memory_order_release);

            header.buffer_count = Capacity;
            header.tail         = next;
            header.count        = std::min<u64>(header.count + 1, Capacity - 1);
            WriteHeader(lifo, header);
        }
        return true;
    }

    u64 SharedMemoryCopy::GetSystemMotion(size_t player, Sensor sensor, ::HidSixAxisSensorState *out) const {
        *out = {};
        if (!this->IsActive() || player >= MaxPads) {
            return 0;
        }
        size_t lifos[2];
        GetSensorLifos(sensor, lifos);
        const auto *lifo = reinterpret_cast<const ::HidNpadSixAxisSensorLifo *>(At(m_real, PadsOffset + player * PadSize + SensorsOffset + lifos[0] * sizeof(::HidNpadSixAxisSensorLifo)));
        const Header header = ReadHeader(lifo);
        if (header.count != 0 && header.tail < std::size(lifo->storage)) {
            *out = lifo->storage[header.tail].state;
        }
        return header.count;
    }

}
