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
#include "switch2_vibration.hpp"
#include <algorithm>
#include <iterator>

namespace ams::switch2::vibration {

    namespace {

        bool IsSilent(const Vibration &vibration) {
            return vibration.low == 0 && vibration.high == 0;
        }

    }

    void Strengthen(Vibration *out, const Vibration &other) {
        if (other.low > out->low) {
            out->low       = other.low;
            out->low_pitch = other.low_pitch;
        }
        if (other.high > out->high) {
            out->high       = other.high;
            out->high_pitch = other.high_pitch;
        }
    }

    void Queue::Push(const Vibration &vibration, int64_t now) {
        const bool unchanged = m_count == 0 && IsSilent(vibration) && IsSilent(m_current);
        m_current = vibration;
        m_updated = now;
        if (unchanged) {
            return;
        }
        if (m_count == Capacity) {
            /* Better a little less detail than a delay that keeps growing. */
            Strengthen(&m_entries[1], m_entries[0]);
            std::copy(m_entries + 1, m_entries + Capacity, m_entries);
            std::copy(m_times + 1, m_times + Capacity, m_times);
            --m_count;
            m_merged += now < m_taken + StaleMs;
        }
        m_entries[m_count] = vibration;
        m_times[m_count]   = now;
        ++m_count;
    }

    size_t Queue::Take(Vibration *out, size_t max, int64_t now) {
        if (now >= m_updated + TimeoutMs) {
            m_current = {};
            m_count   = 0;
        } else if (m_count > 0 && now >= m_times[0] + StaleMs) {
            m_count = 0;
        }
        m_taken = now;
        const size_t count = std::min(m_count, max);
        std::copy(m_entries, m_entries + count, out);
        std::copy(m_entries + count, m_entries + m_count, m_entries);
        std::copy(m_times + count, m_times + m_count, m_times);
        std::fill(out + count, out + max, count > 0 ? out[count - 1] : m_count > 0 ? m_entries[0] : m_current);
        m_count -= count;
        return count;
    }

    bool Sender::GetNext(Packet *out, Queue *left, Queue *right, const Mode &mode, int64_t now) {
        size_t waiting = 0;
        int64_t age = 0;
        for (const Queue *queue : { left, right }) {
            if (queue != nullptr) {
                waiting = std::max(waiting, queue->GetCount());
                age     = std::max(age, queue->GetAge(now));
            }
        }
        const bool due = waiting > 0 ? (waiting >= mode.wanted || age >= mode.max_age) : now >= m_sent + RepeatMs;
        if (!due || now < m_sent + mode.interval) {
            return false;
        }

        *out = {};
        out->count = 1;
        bool silent = true;
        const auto take = [&](Queue *queue, Vibration *samples) {
            if (queue == nullptr) {
                return;
            }
            Vibration taken[8];
            const size_t max = mode.merge ? std::size(taken) : mode.max, count = queue->Take(taken, max, now);
            if (mode.merge) {
                for (size_t i = 1; i < count; ++i) {
                    Strengthen(&taken[0], taken[i]);
                }
            } else {
                out->count = std::max(out->count, count);
            }
            std::copy(taken, taken + std::min(max, protocol::MaxVibrationSamples), samples);
            for (size_t i = 0; i < std::max<size_t>(count, 1); ++i) {
                silent = silent && IsSilent(taken[i]);
            }
        };
        take(left, out->left);
        take(right, out->right);

        if (!silent) {
            m_silences = SilentPackets;
        } else if (m_silences == 0) {
            return false;
        } else {
            --m_silences;
        }
        m_sent = now;
        return true;
    }

}
