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
#include <stratosphere.hpp>
#include "hid_shared_memory_copy.hpp"

namespace ams::mitm::hid::shared_memory {

    /* Sets aside the memory for the copy. Without it games get the original, and the motion of virtual controllers is missing. */
    void Launch();
    bool IsAvailable();

    /* Called when a game asks for its shared memory. While a session is open, the copy follows the memory behind the given handle, which is closed afterwards. */
    /* Returns a number to close it with, or 0 if the game has to make do with the original. */
    u32 Open(Handle handle);
    void Close(u32 id);
    Handle GetCopyHandle();

    /* Does nothing unless a game is running. */
    void AddMotion(size_t player, Sensor sensor, const switch2::motion::Sample &sample);

    /* Writes down what became of the motion since the last call. */
    void LogMotion();

}
