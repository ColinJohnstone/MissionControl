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
#include <stratosphere.hpp>

namespace ams::mitm::btm::condition {

    /*
     * The hid service learns from btm which controllers are connected, and waits for an event that tells it to look again. btm doesn't know about controllers that don't use
     * the HID profile, so they are added to its answer. To be able to announce them as well, hid is given an event of our own, which repeats what btm says.
     */

    /* Starts repeating the given event. The handle of our own is returned. */
    os::NativeHandle Open(os::NativeHandle handle);
    void NotifyChange();

    /* Whether controllers can be announced this way. */
    bool IsAvailable();

}
