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
#include "switch2_storage.hpp"
#include <stratosphere.hpp>

namespace ams::switch2::storage {

    namespace {

        constexpr const char Directory[] = "sdmc:/config/MissionControl";
        constexpr const char Path[]      = "sdmc:/config/MissionControl/switch2_controllers.bin";

    }

    void Load(KnownControllers *out) {
        *out = {};

        fs::FileHandle file;
        if (R_FAILED(fs::OpenFile(std::addressof(file), Path, fs::OpenMode_Read))) {
            return;
        }
        ON_SCOPE_EXIT { fs::CloseFile(file); };

        if (R_FAILED(fs::ReadFile(file, 0, out, sizeof(*out))) || out->count > MaxKnown) {
            *out = {};
        }
    }

    bool Save(const KnownControllers &known) {
        /* Fails if they're already there, which is fine. */
        static_cast<void>(fs::CreateDirectory("sdmc:/config"));
        static_cast<void>(fs::CreateDirectory(Directory));
        static_cast<void>(fs::CreateFile(Path, sizeof(known)));

        fs::FileHandle file;
        if (R_FAILED(fs::OpenFile(std::addressof(file), Path, fs::OpenMode_Write))) {
            return false;
        }
        ON_SCOPE_EXIT { fs::CloseFile(file); };
        return R_SUCCEEDED(fs::WriteFile(file, 0, std::addressof(known), sizeof(known), fs::WriteOption::Flush));
    }

}
