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
#include "switch2_protocol.hpp"

/* Games describe a vibration by a new strength and pitch every few milliseconds. What it feels like depends on all of them arriving, in order. */
/* No Switch dependencies. All times are in milliseconds. */

namespace ams::switch2::vibration {

    using protocol::Vibration;

    /* Per band, whichever is stronger. */
    void Strengthen(Vibration *out, const Vibration &other);

    /* What a game wants from one motor and wasn't sent yet. */
    class Queue {
        private:
            static constexpr size_t Capacity = 6;
            static constexpr int64_t TimeoutMs = 3'000;     /* in case a game leaves without switching it off */
            static constexpr int64_t StaleMs   = 100;       /* entries from before the controller was there */

            Vibration m_entries[Capacity] = {}, m_current = {};
            int64_t m_times[Capacity] = {}, m_updated = 0, m_taken = 0;
            size_t m_count = 0;
            uint32_t m_merged = 0;
        public:
            void Push(const Vibration &vibration, int64_t now);

            /* Takes the oldest entries and returns how many there were. The rest is filled with what the motor should go on doing. */
            size_t Take(Vibration *out, size_t max, int64_t now);

            size_t GetCount() const { return m_count; }
            int64_t GetAge(int64_t now) const { return m_count > 0 ? now - m_times[0] : 0; }
            uint32_t GetMerged() const { return m_merged; }     /* entries that were lost because they couldn't be sent quickly enough */
    };

    struct Packet {
        Vibration left[protocol::MaxVibrationSamples], right[protocol::MaxVibrationSamples];
        size_t count;
    };

    struct Mode {
        const char *name;
        int64_t interval;   /* between packets, at least */
        size_t wanted;      /* wait for this many entries, */
        int64_t max_age;    /* but not longer than this */
        size_t max;         /* per packet */
        bool merge;         /* only send the strongest */
    };

    /* Decides when it's time for a packet, and what goes in there. */
    class Sender {
        private:
            static constexpr int64_t RepeatMs = 8;      /* a vibration fades out unless it's repeated */
            static constexpr int SilentPackets = 3;     /* in case one gets lost */

            int64_t m_sent = 0;
            int m_silences = 0;
        public:
            /* Either queue can be missing, for controllers with a single motor. */
            bool GetNext(Packet *out, Queue *left, Queue *right, const Mode &mode, int64_t now);
            bool IsActive() const { return m_silences > 0; }
    };

}
