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
#include "../bluetooth_mitm/bluetooth/bluetooth_types.hpp"
#include "switch2_protocol.hpp"

/* Support for Switch 2 controllers (Pro Controller 2, Joy-Con 2) over Bluetooth LE. */
/* The controllers are driven directly through btdrv's GATT client. The Pro Controller 2 is presented to the system as a regular Pro Controller, Joy-Con 2 as hid:dbg virtual controllers. */
namespace ams::switch2 {

    void Launch();

    /* Called from the Bluetooth core event thread when the console starts or stops searching for controllers. */
    void NotifyInquiryStatus(bool started);

    /* Called when the system starts or stops a search. Returns true if it was our turn to search, in which case the system's request must not be carried out. */
    bool AbsorbStartInquiry(u32 services, s64 duration);
    bool AbsorbStopInquiry();
    void NotifyStartInquiryResult(Result result);

    /* Called from the Bluetooth core event thread for every BLE event. Returns true if the event was ours and must not reach btm. */
    bool HandleBleEvent(bluetooth::BleEventType type, const bluetooth::BleEventInfo *info);

    /* Called when a game sets the vibration of a controller. The handle is that of the hid service: style, player and motor (0 left, 1 right). */
    void SetVibration(u32 handle, float low, float low_hz, float high, float high_hz);
    void NotifyVibration();     /* once all values that belong together are set */
    void StopVibration();

    /* For the log. */
    void RecordVibration(u32 motor, const protocol::Vibration &value);

    /* Whether the Pro Controller 2 is presented as a regular Pro Controller, see controllers/switch2_pro_controller.hpp. */
    bool IsNativeModeEnabled();
    void RequestDisconnect(const bluetooth::Address &address);

    /* Whether there are controllers whose motion games could be interested in. */
    bool IsMotionWanted();

    /* Called when the console wakes up or prepares for sleep or shutdown. Our connections are closed by the time this returns. */
    void NotifyPowerState(bool awake);

    /* Called when the system failed to pick up a BLE event in time. */
    void NotifyUnreadEvent(bluetooth::BleEventType type);

    /* The same for the other two event channels, which can also mention our controllers. */
    bool HandleCoreEvent(bluetooth::EventType type, const bluetooth::EventInfo *info);
    bool HandleHidEvent(bluetooth::HidEventType type, const bluetooth::HidEventInfo *info);

    /* Called before a BLE command from the system is carried out. Returns true if it must be answered with success instead. */
    bool AbsorbSystemCall(u32 command, bool flag);

    /* Called with the result of a BLE command from the system. Returns the result to give back. */
    Result HandleSystemCall(u32 command, bool flag, Result result);

}
