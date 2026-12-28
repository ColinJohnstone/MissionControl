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

/* The list of controllers that remember this console, kept on the SD card. */
namespace ams::switch2::storage {

    constexpr std::size_t MaxKnown = 8;

    struct KnownControllers {
        std::uint32_t count;
        std::uint8_t addresses[MaxKnown][6];
    };

    /* Leaves the list empty if there's nothing usable. */
    void Load(KnownControllers *out);
    bool Save(const KnownControllers &known);

}
