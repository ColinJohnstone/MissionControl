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
#include "switch2_motion.hpp"
#include <algorithm>
#include <cmath>

namespace ams::switch2::motion {

    namespace {

        constexpr float Pi             = 3.14159265358979f;
        constexpr float AccelScale     = 8.0f / 32767.0f;
        constexpr float GyroScale      = 2000.0f / 360.0f / 32767.0f;
        constexpr float MaxBias        = 100.0f;    /* 6 degrees per second */
        constexpr float LyingNoise     = 8.0f, HeldNoise = 20.0f;
        constexpr float LevelingRate   = 0.5f;      /* per second */

        float Length(const float v[3]) {
            return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        }

        void Cross(float out[3], const float a[3], const float b[3]) {
            out[0] = a[1] * b[2] - a[2] * b[1];
            out[1] = a[2] * b[0] - a[0] * b[2];
            out[2] = a[0] * b[1] - a[1] * b[0];
        }

    }

    /* The gyroscope doesn't read exactly zero while lying still. */
    void Tracker::FollowBias(const int16_t gyro[3]) {
        for (size_t i = 0; i < 3; ++i) {
            m_sum[i]         += gyro[i];
            m_sum_squares[i] += static_cast<float>(gyro[i]) * gyro[i];
        }
        if (++m_count < StillWindow) {
            return;
        }

        float mean[3], noise = 0.0f, offset = 0.0f;
        for (size_t i = 0; i < 3; ++i) {
            mean[i] = m_sum[i] / m_count;
            noise   = std::max(noise, std::sqrt(std::max(0.0f, m_sum_squares[i] / m_count - mean[i] * mean[i])));
            offset  = std::max(offset, std::abs(mean[i]));
            m_sum[i] = m_sum_squares[i] = 0.0f;
        }
        m_count = 0;

        if (noise < HeldNoise && offset < MaxBias) {
            /* A hand is never quite still, so be careful unless it's clear that nobody is holding the controller. */
            const float weight = !m_bias_known ? 1.0f : noise < LyingNoise ? 0.3f : 0.02f;
            for (size_t i = 0; i < 3; ++i) {
                m_bias[i] += (mean[i] - m_bias[i]) * weight;
            }
            m_bias_known = true;
        }
    }

    /* Rotates about the controller's own axes, in radians. */
    void Tracker::Rotate(const float rotation[3]) {
        const float angle = Length(rotation);
        const float s = angle > 1e-6f ? std::sin(angle / 2) / angle : 0.5f, c = std::cos(angle / 2);
        const float x = rotation[0] * s, y = rotation[1] * s, z = rotation[2] * s;

        const float q[4] = {
            m_q[0] * c - m_q[1] * x - m_q[2] * y - m_q[3] * z,
            m_q[0] * x + m_q[1] * c + m_q[2] * z - m_q[3] * y,
            m_q[0] * y - m_q[1] * z + m_q[2] * c + m_q[3] * x,
            m_q[0] * z + m_q[1] * y - m_q[2] * x + m_q[3] * c,
        };
        const float length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        for (size_t i = 0; i < 4; ++i) {
            m_q[i] = q[i] / length;
        }
    }

    /* Where down is according to the current orientation, as seen from the controller. */
    void Tracker::GetDown(float out[3]) const {
        out[0] = -2 * (m_q[1] * m_q[3] - m_q[0] * m_q[2]);
        out[1] = -2 * (m_q[2] * m_q[3] + m_q[0] * m_q[1]);
        out[2] = -(1 - 2 * (m_q[1] * m_q[1] + m_q[2] * m_q[2]));
    }

    Sample Tracker::Update(const int16_t accel[3], const int16_t gyro[3], uint32_t elapsed_us) {
        this->FollowBias(gyro);

        const float seconds = elapsed_us / 1'000'000.0f;
        Sample out = {};
        out.delta_ns = static_cast<uint64_t>(elapsed_us) * 1'000;

        float rotation[3];
        for (size_t i = 0; i < 3; ++i) {
            /* The sensor reports what is holding the controller up, games expect the direction of gravity. */
            out.acceleration[i]     = -accel[i] * AccelScale;
            out.angular_velocity[i] = (gyro[i] - m_bias[i]) * GyroScale;
            m_angle[i]             += out.angular_velocity[i] * seconds;
            out.angle[i]            = m_angle[i];
            rotation[i]             = out.angular_velocity[i] * 2 * Pi * seconds;
        }
        this->Rotate(rotation);

        /* Gravity shows which way is down whenever the controller isn't being shaken. This keeps the errors of the gyroscope from adding up. */
        if (const float g = Length(out.acceleration); g > 0.9f && g < 1.1f) {
            const float measured[3] = { out.acceleration[0] / g, out.acceleration[1] / g, out.acceleration[2] / g };
            float expected[3], correction[3];
            for (int i = m_level ? 1 : 20; i > 0; --i) {
                this->GetDown(expected);
                Cross(correction, measured, expected);
                if (Length(correction) < 0.01f && measured[0] * expected[0] + measured[1] * expected[1] + measured[2] * expected[2] < 0) {
                    correction[0] = 1.0f;   /* upside down, so any direction will do */
                }
                for (auto &c : correction) {
                    c *= m_level ? std::min(1.0f, LevelingRate * seconds) : 0.8f;
                }
                this->Rotate(correction);
            }
            m_level = true;
        }

        const float w = m_q[0], x = m_q[1], y = m_q[2], z = m_q[3];
        const float direction[3][3] = {
            { 1 - 2 * (y * y + z * z), 2 * (x * y + w * z),     2 * (x * z - w * y)     },
            { 2 * (x * y - w * z),     1 - 2 * (x * x + z * z), 2 * (y * z + w * x)     },
            { 2 * (x * z + w * y),     2 * (y * z - w * x),     1 - 2 * (x * x + y * y) },
        };
        std::copy(&direction[0][0], &direction[0][0] + 9, &out.direction[0][0]);
        return out;
    }

}
