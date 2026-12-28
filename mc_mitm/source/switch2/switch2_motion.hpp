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
#include <cstddef>
#include <cstdint>

/* Turns the readings of the motion sensors into what games expect of them. No Switch dependencies. */

namespace ams::switch2::motion {

    /* x right, y forward, z up. The same as the system's own format. */
    struct Sample {
        uint64_t delta_ns;
        float acceleration[3];      /* in G, pointing down while lying still */
        float angular_velocity[3];  /* in turns per second */
        float angle[3];             /* sum of the above, in turns */
        float direction[3][3];      /* the controller's x, y and z axes, as seen from the room */
    };

    class Tracker {
        private:
            static constexpr size_t StillWindow = 100;  /* half a second */

            float m_q[4] = { 1.0f, 0.0f, 0.0f, 0.0f };  /* from the controller to the room */
            float m_angle[3] = {};
            float m_bias[3] = {};
            bool m_bias_known = false, m_level = false;

            size_t m_count = 0;
            float m_sum[3] = {}, m_sum_squares[3] = {};
        private:
            void FollowBias(const int16_t gyro[3]);
            void Rotate(const float rotation[3]);
            void GetDown(float out[3]) const;
        public:
            Sample Update(const int16_t accel[3], const int16_t gyro[3], uint32_t elapsed_us);
            const float *GetBias() const { return m_bias; }
    };

}
