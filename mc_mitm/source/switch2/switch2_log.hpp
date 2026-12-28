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

namespace ams::switch2::log {

    void Launch();

    /* Adds a line to sdmc:/config/MissionControl/switch2.log. Cheap: the file itself is written in the background. */
    void Write(const char *format, ...) __attribute__((format(printf, 1, 2)));
    void WriteHex(const char *label, const void *data, std::size_t size);

}
