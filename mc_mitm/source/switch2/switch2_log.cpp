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
#include "switch2_log.hpp"
#include "../mcmitm_config.hpp"
#include <stratosphere.hpp>
#include <cstdarg>

namespace ams::switch2::log {

    namespace {

        struct LogFile { const char *path, *old_path; };
        constexpr LogFile LogFiles[] = {
            { "sdmc:/config/MissionControl/switch2.log", "sdmc:/config/MissionControl/switch2.old.log" },
            { "sdmc:/switch2.log",                       "sdmc:/switch2.old.log"                       },  /* if the above can't be written */
        };
        constexpr s64 MaxLogSize = 256_KB;

        constinit os::SdkMutex g_lock;

        Result Append(const LogFile &log, const char *data, size_t size) {
            bool exists;
            R_TRY(fs::HasFile(std::addressof(exists), log.path));
            if (!exists) {
                R_TRY(fs::CreateFile(log.path, 0));
            }

            s64 offset;
            {
                fs::FileHandle file;
                R_TRY(fs::OpenFile(std::addressof(file), log.path, fs::OpenMode_Write | fs::OpenMode_AllowAppend));
                ON_SCOPE_EXIT { fs::CloseFile(file); };

                R_TRY(fs::GetFileSize(std::addressof(offset), file));
                R_TRY(fs::WriteFile(file, offset, data, size, fs::WriteOption::Flush));
            }

            /* Keep one previous log so the file can't grow without limit. */
            if (offset + static_cast<s64>(size) > MaxLogSize) {
                static_cast<void>(fs::DeleteFile(log.old_path));
                R_TRY(fs::RenameFile(log.path, log.old_path));
            }

            R_SUCCEED();
        }

    }

    void Write(const char *format, ...) {
        if (!mitm::GetGlobalConfig()->switch2.enable_log) {
            return;
        }

        std::scoped_lock lk(g_lock);

        char line[0x200];
        const s64 ms = os::GetSystemTick().ToTimeSpan().GetMilliSeconds();
        int length = util::SNPrintf(line, sizeof(line), "[%6lld.%03lld] ", static_cast<long long>(ms / 1000), static_cast<long long>(ms % 1000));

        std::va_list args;
        va_start(args, format);
        length += util::VSNPrintf(line + length, sizeof(line) - length - 1, format, args);
        va_end(args);

        length = std::min<int>(length, sizeof(line) - 2);
        line[length++] = '\n';
        for (const auto &log : LogFiles) {
            if (R_SUCCEEDED(Append(log, line, length))) {
                break;
            }
        }
    }

    void WriteHex(const char *label, const void *data, size_t size) {
        constexpr size_t MaxBytes = 0x80;
        char hex[MaxBytes * 2 + 1] = {};
        const u8 *bytes = static_cast<const u8 *>(data);
        for (size_t i = 0; i < std::min(size, MaxBytes); ++i) {
            util::SNPrintf(hex + i * 2, 3, "%02x", bytes[i]);
        }
        Write("%s (%zu bytes): %s", label, size, hex);
    }

}
