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
#include "hid_mitm_service.hpp"
#include "../switch2/switch2_manager.hpp"

namespace ams::mitm::hid {

    HidMitmService::~HidMitmService() {
        /* The game was closed. */
        switch2::StopVibration();
    }

    Result HidMitmService::SendVibrationValue(u32 handle, VibrationValue value, const sf::ClientAppletResourceUserId &aruid) {
        AMS_UNUSED(aruid);
        switch2::SetVibration(handle, value.amp_low, value.freq_low, value.amp_high, value.freq_high);
        R_THROW(sm::mitm::ResultShouldForwardToSession());
    }

    Result HidMitmService::SendVibrationValues(u64 aruid, const sf::InPointerArray<u32> &handles, const sf::InPointerArray<VibrationValue> &values) {
        AMS_UNUSED(aruid);
        for (size_t i = 0; i < std::min(handles.GetSize(), values.GetSize()); ++i) {
            switch2::SetVibration(handles[i], values[i].amp_low, values[i].freq_low, values[i].amp_high, values[i].freq_high);
        }
        R_THROW(sm::mitm::ResultShouldForwardToSession());
    }

}
