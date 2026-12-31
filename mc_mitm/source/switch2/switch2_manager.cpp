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
#include "switch2_manager.hpp"
#include "switch2_protocol.hpp"
#include "switch2_log.hpp"
#include "switch2_storage.hpp"
#include "switch2_motion.hpp"
#include "switch2_vibration.hpp"
#include "../hid_mitm/hid_shared_memory.hpp"
#include "../btm_mitm/btm_device_condition.hpp"
#include "../controllers/controller_management.hpp"
#include "../mcmitm_config.hpp"
#include "../mcmitm_initialization.hpp"
#include "../utils.hpp"
#include "../bluetooth_mitm/bluetooth/bluetooth_core.hpp"
#include "../bluetooth_mitm/bluetooth/bluetooth_ble.hpp"
#include <cstring>

namespace ams::switch2 {

    using namespace protocol;

    namespace {

        constexpr s32 ThreadPriority = -7;
        constexpr size_t ThreadStackSize = 0x4000;
        alignas(os::ThreadStackAlignment) constinit u8 g_thread_stack[ThreadStackSize];
        constinit os::ThreadType g_thread;

        alignas(os::MemoryPageSize) constinit u8 g_hdls_work_buffer[os::MemoryPageSize];
        constinit HiddbgHdlsSessionId g_hdls_session;
        constinit bool g_hdls_ready = false;

        constexpr size_t MaxControllers       = 4;
        constexpr u8     InvalidClientIf      = 0xff;
        constexpr u16    AttMtu               = 0x200;
        constexpr s64    TickIntervalMs       = 50;
        constexpr s64    TurnMs               = 6'000;   /* our share of the time while the console searches for controllers; its own turns take 11 seconds */
        constexpr s64    MaxTurnMs            = 14'000;  /* the system restarts Bluetooth if a search hasn't ended after 22 seconds */
        constexpr s64    TurnResetMs          = 5'000;
        constexpr s64    StuckInquiryMs       = 30'000;
        constexpr s64    RescanMs             = 60'000;  /* in case a scan ended without us noticing */
        constexpr s64    ScanEventGraceMs     = 1'000;
        constexpr s64    RegisterTimeoutMs    = 3'000;
        constexpr s64    ConnectTimeoutMs     = 12'000;
        constexpr s64    DiscoveryTimeoutMs   = 12'000;
        constexpr s64    DiscoveryIntervalMs  = 250;
        constexpr s64    StepTimeoutMs        = 700;
        constexpr s64    SilenceTimeoutMs     = 4'000;   /* controllers report constantly, even when nothing is pressed */
        constexpr s64    SilenceSuspectMs     = 1'000;
        constexpr int    StepAttempts         = 3;
        constexpr s64    ListenAfterConnectMs = 30'000;  /* how long to wait for further known controllers once one is connected */
        constexpr s64    ListenQuietMs        = 4'000;   /* stay out of the way while the system sets up Bluetooth */
        constexpr s64    ListenStartMs        = 12'000;
        constinit std::atomic<bool> g_vibrating = false;

        /* For finding out what feels right: the C button goes through these, with as many taps as the number of the mode. */
        constexpr vibration::Mode VibrationModes[] = {
            { "every detail, together", 8, 2,  5, 3, false },
            { "every detail, one by one", 4, 1, 0, 1, false },
            { "as in build 12", 8, 1, 0, 1, true },
        };
        constexpr vibration::Mode VibrationModeMany = { "every detail, many controllers", 12, 3, 11, 3, false };     /* with more than two there's less radio time for each */
        constinit std::atomic<size_t> g_vibration_mode = 0;

        constexpr s64    PlayerUpdateMs       = 1'000;
        constexpr u16    FastInterval = 6, SafeInterval = 12;   /* in units of 1.25ms */

        /* Arbitrary UUID identifying us as a GATT client. */
        constexpr Uuid128 ClientUuid = {{ 0x6d,0x63,0x2e,0x73,0x77,0x69,0x74,0x63,0x68,0x32,0x2e,0x62,0x6c,0x65,0x00,0x01 }};

        /* Events are copied off the Bluetooth thread into this queue, so nothing slow ever runs there. */
        enum class Characteristic : u8 { None, Input, Response, Other };

        struct Event {
            bluetooth::BleEventType type;
            u32 result;
            u32 conn_id;
            u8 status;
            u8 client_if;
            u8 op_type;
            Characteristic characteristic;
            u16 value;     /* product id, mtu or disconnect reason */
            u16 size;
            bluetooth::Address address;
            u8 data[0x80];
        };

        class EventQueue {
            private:
                static constexpr size_t Capacity = 32;
                os::SdkMutex m_lock;
                Event m_events[Capacity] = {};
                size_t m_head = 0, m_count = 0;
                u32 m_dropped = 0;
            public:
                void Push(const Event &event) {
                    std::scoped_lock lk(m_lock);
                    /* Leave room for control events when input reports are arriving faster than they're handled. */
                    const size_t limit = event.characteristic == Characteristic::Input ? Capacity - 8 : Capacity;
                    if (m_count >= limit) {
                        ++m_dropped;
                        return;
                    }
                    m_events[(m_head + m_count++) % Capacity] = event;
                }

                bool Pop(Event *out) {
                    std::scoped_lock lk(m_lock);
                    if (m_count == 0) {
                        return false;
                    }
                    *out = m_events[m_head];
                    m_head = (m_head + 1) % Capacity;
                    --m_count;
                    return true;
                }

                u32 TakeDropped() {
                    std::scoped_lock lk(m_lock);
                    return std::exchange(m_dropped, 0);
                }
        };

        constinit EventQueue g_queue;

        /* Input reports bypass the queue. Only the newest one matters, playing back old ones just adds delay. */
        struct InputSlot {
            os::SdkMutex lock;
            u32 conn_id = 0xffffffff;
            bool fresh = false;
            u16 size = 0;
            u8 data[0x40] = {};
            u32 received = 0, replaced = 0;
            s64 last_ms = 0, max_gap_ms = 0;
        };
        constinit InputSlot g_inputs[MaxControllers];
        os::Event g_wake_event(os::EventClearMode_AutoClear);

        /* State shared with the Bluetooth thread, used to decide which events belong to us. */
        constinit std::atomic<bool> g_launched     = false;
        constinit std::atomic<bool> g_registering  = false;
        constinit std::atomic<bool> g_scanning     = false;
        constinit std::atomic<u8>   g_client_if    = InvalidClientIf;

        /* The system's search for controllers. It never finishes if we touch the BLE scanner in the meantime, which makes the system restart Bluetooth. */
        /* So we take turns: during ours the system is merely told that its search is running. */
        enum class Inquiry : u8 { None, System, Ours };
        constinit std::atomic<Inquiry> g_inquiry = Inquiry::None;
        constinit std::atomic<bool> g_next_turn_ours = true;
        constinit std::atomic<s64>  g_inquiry_started = 0, g_inquiry_ended = 0;
        constinit std::atomic<bool> g_turn_cancelled = false;

        constexpr u32 InvalidConnId = 0xffffffff;
        constinit std::atomic<u32> g_conn_ids[MaxControllers] = { InvalidConnId, InvalidConnId, InvalidConnId, InvalidConnId };

        /* Set on the Bluetooth thread the moment a connection opens, since related events can follow before our own thread has run. */
        constinit std::atomic<u32> g_pending_conn_id = InvalidConnId;

        /* Trailing scan events can still arrive shortly after a scan was stopped. */
        constinit std::atomic<s64> g_scan_events_until = 0;

        constinit std::atomic<u32> g_connect_timeouts = 0;
        constinit std::atomic<bool> g_connect_failed = false;
        constinit std::atomic<bool> g_extend_scan = false;

        /* The system registers its own GATT clients at boot, which can use up every slot there is. We note them so one can be borrowed. */
        constexpr size_t MaxSystemClients = 8;
        constinit os::SdkMutex g_system_clients_lock;
        constinit u8 g_system_clients[MaxSystemClients] = {};
        constinit size_t g_system_client_count = 0;
        constinit std::atomic<bool> g_seen_system_clients = false;

        void UpdateSystemClients(u8 client_if, bool registered) {
            std::scoped_lock lk(g_system_clients_lock);
            for (size_t i = 0; i < g_system_client_count; ++i) {
                if (g_system_clients[i] == client_if) {
                    if (!registered) {
                        g_system_clients[i] = g_system_clients[--g_system_client_count];
                    }
                    return;
                }
            }
            g_seen_system_clients = g_seen_system_clients || registered;
            if (registered && g_system_client_count < MaxSystemClients) {
                g_system_clients[g_system_client_count++] = client_if;
            }
        }

        /* Slots are taken from the end, since the system itself hands them out from the start. */
        u8 GetBorrowedClient(size_t index) {
            std::scoped_lock lk(g_system_clients_lock);
            return index < g_system_client_count ? g_system_clients[g_system_client_count - 1 - index] : InvalidClientIf;
        }

        size_t GetSystemClientCount() {
            std::scoped_lock lk(g_system_clients_lock);
            return g_system_client_count;
        }

        /* Addresses of our controllers, so their links can be recognised whichever client they're reported to. */
        /* They're kept after a disconnect, because related events can still trail in. */
        constinit std::atomic<u64> g_addresses[MaxControllers] = {};

        /* Connections the system opened for itself. btm aborts (2143-0272) when it's told about any other. */
        constexpr size_t MaxSystemConnections = 8;
        constinit u32 g_system_conn_ids[MaxSystemConnections] = {};     /* only used on the Bluetooth thread */
        constinit size_t g_system_conn_count = 0;

        /* Set once we've used Bluetooth LE. From then on the system only gets LE events that are certainly its own. */
        constinit std::atomic<bool> g_isolated = false;

        /* There's only one BLE scanner and the system uses it too. Its wishes are noted here, so the scanner can be handed back as expected. */
        constinit std::atomic<bool> g_system_scanning = false;
        constinit std::atomic<int>  g_system_filter   = -1;     /* -1 until the system has set it */
        constinit std::atomic<bool> g_used_scanner    = false;
        constinit std::atomic<int>  g_own_filter_events = 0;

        /* Switching Bluetooth LE off ends every connection and scan, without us being told in any other way. */
        constinit std::atomic<bool> g_ble_enabled      = true;
        constinit std::atomic<bool> g_ble_lost         = false;
        constinit std::atomic<s64>  g_last_system_call = 0;

        constinit std::atomic<bool> g_awake = true;
        os::Event g_sleep_ready_event(os::EventClearMode_AutoClear);

        /* Only used on our own thread. */
        constinit storage::KnownControllers g_known = {};
        constinit u8 g_host_address[6] = {};
        constinit bool g_host_address_known = false;

        constinit std::atomic<u32> g_vibration_strongest_low = 0, g_vibration_strongest_high = 0;
        constexpr size_t MaxPlayers = 8;
        constinit os::SdkMutex g_vibration_lock;
        constinit vibration::Queue g_vibration[MaxPlayers][2] = {};     /* what games want the controllers to do, by player and motor */

        /* An example of what games ask for, for the log. */
        struct TracedVibration { u16 ms; u8 motor; Vibration value; };
        constinit TracedVibration g_trace[48] = {};
        constinit size_t g_trace_count = 0;
        constinit s64 g_trace_started = 0;
        constinit int g_traces = 0;
        constexpr int MaxTraces = 4;
        constinit std::atomic<u32> g_vibration_packets = 0, g_vibration_samples = 0;

        constinit std::atomic<bool> g_disconnect_requests[MaxControllers] = {};
        constinit std::atomic<u32> g_vibration_calls = 0;

        bool IsRumbleEnabled() { return mitm::GetGlobalConfig()->general.enable_rumble; }
        bool IsMotionEnabled() { return mitm::GetGlobalConfig()->general.enable_motion; }

        /* The player lights of the console's own controllers, which is how virtual ones are told who they belong to. */
        int GetPlayerFromLights(u8 lights) {
            constexpr u8 Patterns[MaxPlayers] = { 0x1, 0x3, 0x7, 0xf, 0x9, 0x5, 0xd, 0x6 };
            for (size_t i = 0; i < MaxPlayers; ++i) {
                if (Patterns[i] == (lights & 0xf)) {
                    return i;
                }
            }
            return -1;
        }

        bool IsRememberingEnabled() { return mitm::GetGlobalConfig()->switch2.remember; }

        void FetchHostAddress() {
            if (g_host_address_known || hos::GetVersion() < hos::Version_12_0_0) {
                return;
            }
            static constinit BtdrvAdapterProperty s_property = {};
            const Result rc = btdrvGetAdapterProperty(BtdrvAdapterPropertyType_Address, &s_property);
            if (R_FAILED(rc)) {
                log::Write("console address not available: 0x%x", rc.GetValue());
                return;
            }
            std::memcpy(g_host_address, s_property.data, sizeof(g_host_address));
            for (const u8 b : g_host_address) {
                g_host_address_known = g_host_address_known || b != 0;
            }
        }

        void Remember(const bluetooth::Address &address) {
            for (size_t i = 0; i < g_known.count; ++i) {
                if (std::memcmp(g_known.addresses[i], &address, sizeof(address)) == 0) {
                    return;
                }
            }
            if (g_known.count == storage::MaxKnown) {
                /* Make room by forgetting the oldest one. */
                std::memmove(g_known.addresses[0], g_known.addresses[1], sizeof(g_known.addresses) - sizeof(g_known.addresses[0]));
                --g_known.count;
            }
            std::memcpy(g_known.addresses[g_known.count++], &address, sizeof(address));
            log::Write("list of known controllers %s, %u entries", storage::Save(g_known) ? "saved" : "couldn't be saved", g_known.count);
        }

        bool IsSystemConnection(u32 conn_id) {
            for (size_t i = 0; i < g_system_conn_count; ++i) {
                if (g_system_conn_ids[i] == conn_id) {
                    return true;
                }
            }
            return false;
        }

        void UpdateSystemConnections(u32 conn_id, bool connected) {
            for (size_t i = 0; i < g_system_conn_count; ++i) {
                if (g_system_conn_ids[i] == conn_id) {
                    if (!connected) {
                        g_system_conn_ids[i] = g_system_conn_ids[--g_system_conn_count];
                    }
                    return;
                }
            }
            if (connected && g_system_conn_count < MaxSystemConnections) {
                g_system_conn_ids[g_system_conn_count++] = conn_id;
            }
        }

        constinit std::atomic<u32> g_advertisements = 0;
        constinit std::atomic<u32> g_scan_samples = 0;
        constexpr u8 OpTypeScanSample = 0xee;
        constexpr u8 OpTypeWithheld   = 0xef;
        constexpr u8 OpTypeCoreEvent  = 0xf0;
        constexpr u8 OpTypeHidEvent   = 0xf1;
        constexpr u8 OpTypeSystemCall = 0xf2;
        constexpr u8 OpTypeUnread     = 0xf3;
        constexpr u8 OpTypeInquiry    = 0xf4;

        u64 PackAddress(const bluetooth::Address &address) {
            u64 out = 0;
            std::memcpy(&out, &address, sizeof(address));
            return out;
        }

        bool IsOurAddress(const bluetooth::Address &address) {
            const u64 packed = PackAddress(address);
            for (const auto &ours : g_addresses) {
                if (packed != 0 && ours == packed) {
                    return true;
                }
            }
            return false;
        }

        enum class ConnectMethod : u8 { Own, Borrowed };
        constexpr const char *ConnectMethodNames[] = { "own client", "borrowed client" };

        bool IsOurConnection(u32 conn_id) {
            if (conn_id != InvalidConnId && g_pending_conn_id == conn_id) {
                return true;
            }
            for (const auto &id : g_conn_ids) {
                if (conn_id != InvalidConnId && id == conn_id) {
                    return true;
                }
            }
            return false;
        }

        /* Byte order of 128-bit UUIDs on this system. Worked out when the first controller is discovered. */
        constinit bool g_uuid_little_endian = true;

        BtdrvGattAttributeUuid MakeUuid(const Uuid128 &uuid, bool little_endian) {
            BtdrvGattAttributeUuid out = {};
            out.size = sizeof(uuid.b);
            for (size_t i = 0; i < sizeof(uuid.b); ++i) {
                out.uuid[i] = little_endian ? uuid.b[sizeof(uuid.b) - 1 - i] : uuid.b[i];
            }
            return out;
        }

        BtdrvGattId MakeGattId(const Uuid128 &uuid) {
            BtdrvGattId out = {};
            out.uuid = MakeUuid(uuid, g_uuid_little_endian);
            return out;
        }

        BtdrvGattId MakeCccdId() {
            BtdrvGattId out = {};
            out.uuid.size = 2;
            out.uuid.uuid[0] = 0x02;
            out.uuid.uuid[1] = 0x29;
            return out;
        }

        s64 NowMs() {
            return os::GetSystemTick().ToTimeSpan().GetMilliSeconds();
        }

        const char *GetProductName(u16 pid) {
            switch (pid) {
                case ProductIdJoyCon2Left:    return "Joy-Con 2 (L)";
                case ProductIdJoyCon2Right:   return "Joy-Con 2 (R)";
                case ProductIdProController2: return "Pro Controller 2";
                default:                      return "Unknown";
            }
        }

        enum class Step : u8 {
            Idle,
            Connecting,
            ConfigureMtu,
            Discover,
            SubscribeResponse,
            SubscribeExtResponse,
            ReadFactoryInfo,
            ReadPrimaryCalibration,
            ReadSecondaryCalibration,
            ReadUserCalibration,
            PairAddress,
            PairKey,
            PairConfirm,
            PairStore,
            SetLeds,
            SetFeatureMask,
            SetUpVibration,
            EnableFeatures,
            PlayConnected,
            SubscribeInput,
            Running,
        };

        constexpr const char *StepNames[] = {
            "Idle", "Connecting", "ConfigureMtu", "Discover", "SubscribeResponse", "SubscribeExtResponse", "ReadFactoryInfo",
            "ReadPrimaryCalibration", "ReadSecondaryCalibration", "ReadUserCalibration",
            "PairAddress", "PairKey", "PairConfirm", "PairStore", "SetLeds", "SetFeatureMask", "SetUpVibration", "EnableFeatures", "PlayConnected", "SubscribeInput", "Running",
        };

        Result EnsureHdls() {
            if (!g_hdls_ready) {
                R_TRY(hiddbgInitialize());
                ON_RESULT_FAILURE { hiddbgExit(); };
                R_TRY(hiddbgAttachHdlsWorkBuffer(&g_hdls_session, g_hdls_work_buffer, sizeof(g_hdls_work_buffer)));
                g_hdls_ready = true;
            }
            R_SUCCEED();
        }

        size_t CountLinks();

        class Controller {
            private:
                size_t m_index = 0;
                Step m_step = Step::Idle;
                int m_attempts = 0;
                s64 m_step_start = 0, m_deadline = 0, m_next_probe = 0;
                int m_probes = 0;

                bluetooth::Address m_address = {};
                u16 m_pid = 0;
                u8 m_client_if = InvalidClientIf;
                ConnectMethod m_method = ConnectMethod::Own;
                bool m_new = false;     /* paired with the sync button, as opposed to coming back by itself */
                u32 m_conn_id = InvalidConnId;

                StickCalibration m_left_calibration = DefaultStickCalibration, m_right_calibration = DefaultStickCalibration;
                u32 m_body_color = 0xff232323, m_button_color = 0xffa0a0a0, m_grip_color = 0xff323232;

                /* What the system sees: either a regular controller, or a virtual one made with hid:dbg. */
                std::shared_ptr<controller::Switch2ProController> m_native;
                bool m_attached = false;
                /* The system drops virtual controllers when it rearranges players. They come back at the press of a button, like any other controller. */
                bool m_dropped = false, m_released = false;
                s64 m_attach_after = 0;

                int m_player = -1;
                u8 m_lights = 0;
                vibration::Sender m_vibration;
                s64 m_test_next = 0;
                int m_test_step = 0, m_test_steps = 0;
                bool m_c_pressed = false;
                u8 m_vibration_sequence = 0;
                u32 m_vibration_errors = 0;

                motion::Tracker m_motion;
                bool m_motion_started = false;
                u32 m_motion_last = 0;
                s64 m_clock_checked = 0;
                u32 m_clock_count = 0, m_clock_unit = 1'000;
                HiddbgHdlsHandle m_handle = {};
                u32 m_report_count = 0, m_last_buttons = 0;
                Result m_last_state_result = ResultSuccess();

            public:
                constexpr Controller() = default;

                void SetIndex(size_t index) { m_index = index; }
                bool IsIdle() const { return m_step == Step::Idle; }
                bool IsSettingUp() const { return m_step != Step::Idle && m_step != Step::Running; }
                bool IsConnection(u32 conn_id) const { return !this->IsIdle() && m_conn_id == conn_id && conn_id != InvalidConnId; }
                bool IsConnecting(const bluetooth::Address &address) const { return m_step == Step::Connecting && utils::BluetoothAddressCompare(m_address, address); }
                ConnectMethod GetMethod() const { return m_method; }
                bool IsMadeWith(u8 client_if) const { return m_client_if == client_if; }
                bool HasAddress(const bluetooth::Address &address) const { return !this->IsIdle() && utils::BluetoothAddressCompare(m_address, address); }

                bool Connect(const bluetooth::Address &address, u16 pid, bool is_new, ConnectMethod method, u8 client_if) {
                    const size_t index = m_index;
                    *this = Controller();
                    m_index   = index;
                    m_address = address;
                    m_pid     = pid;
                    m_client_if = client_if;
                    m_method  = method;
                    m_new     = is_new;
                    g_addresses[m_index] = PackAddress(address);
                    g_isolated = true;

                    /* A report takes up three packets, so ask for a short interval and enough time in each for all of them. No latency, 3s supervision timeout. */
                    const u16 interval = g_connect_timeouts == 0 ? FastInterval : SafeInterval;
                    const BtdrvBleConnectionParameter param = MakeParameters(interval);
                    const Result param_result = btdrvSetBleConnectionParameter(address, &param, true);

                    const Result rc = btdrvConnectGattServer(client_if, address, true, 0);
                    log::Write("[%zu] connecting to %s%s using %s (client_if=%u): interval=%u params=0x%x connect=0x%x", m_index, is_new ? "" : "known ", GetProductName(pid), ConnectMethodNames[static_cast<u8>(method)], client_if, interval, param_result.GetValue(), rc.GetValue());
                    if (R_FAILED(rc)) {
                        return false;
                    }

                    this->EnterStep(Step::Connecting, ConnectTimeoutMs);
                    return true;
                }

                void OnConnected(u32 conn_id) {
                    m_conn_id = conn_id;
                    {
                        InputSlot &slot = g_inputs[m_index];
                        std::scoped_lock lk(slot.lock);
                        slot.conn_id  = conn_id;
                        slot.fresh    = false;
                        slot.received = slot.replaced = 0;
                        slot.last_ms  = slot.max_gap_ms = 0;
                    }
                    g_conn_ids[m_index] = conn_id;
                    g_pending_conn_id = InvalidConnId;
                    g_connect_timeouts = 0;
                    log::Write("[%zu] connected, conn_id=%u", m_index, conn_id);
                    this->Begin(Step::ConfigureMtu);
                }

                void OnDisconnected(u16 reason) {
                    log::Write("[%zu] disconnected during %s, reason=0x%x, reports=%u", m_index, StepNames[static_cast<u8>(m_step)], reason, m_report_count);
                    this->Reset();
                }

                void Reset() {
                    if (m_native != nullptr) {
                        controller::RemoveVirtualHandler(m_address);
                        m_native = nullptr;
                        log::Write("[%zu] removed from the system's list of controllers", m_index);
                    }
                    if (m_attached) {
                        const Result rc = hiddbgDetachHdlsVirtualDevice(m_handle);
                        log::Write("[%zu] detach virtual controller: 0x%x", m_index, rc.GetValue());
                        m_attached = false;
                    }
                    {
                        std::scoped_lock lk(g_inputs[m_index].lock);
                        g_inputs[m_index].conn_id = InvalidConnId;
                        g_inputs[m_index].fresh   = false;
                    }
                    g_conn_ids[m_index] = InvalidConnId;
                    m_conn_id = InvalidConnId;
                    m_step = Step::Idle;
                }

                void Abort(const char *reason) {
                    log::Write("[%zu] giving up: %s", m_index, reason);
                    if (m_conn_id != InvalidConnId) {
                        static_cast<void>(btdrvDisconnectGattServer(m_conn_id));
                    } else {
                        static_cast<void>(btdrvCancelConnectGattServer(m_client_if, m_address, true));
                    }
                    this->Reset();
                }

                void OnMtuConfigured(u16 mtu) {
                    log::Write("[%zu] mtu=%u", m_index, mtu);
                    if (m_step == Step::ConfigureMtu) {
                        this->Advance();
                    }
                }

                void OnDescriptorWritten(u32 result) {
                    if (this->IsSubscribeStep()) {
                        log::Write("[%zu] %s: descriptor written, result=0x%x", m_index, StepNames[static_cast<u8>(m_step)], result);
                        /* The input subscription is only complete once a report has actually arrived. */
                        if (m_step != Step::SubscribeInput) {
                            this->Advance();
                        }
                    }
                }

                void OnResponse(const u8 *data, size_t size) {
                    Response response;
                    if (!ParseResponse(data, size, &response)) {
                        log::WriteHex("unrecognised response", data, size);
                        return;
                    }

                    u32 address = 0; const u8 *memory = nullptr; size_t memory_size = 0;
                    const bool is_memory = ParseMemoryRead(response, &address, &memory, &memory_size);

                    bool expected = false;
                    switch (m_step) {
                        case Step::ReadFactoryInfo:          expected = is_memory && address == MemoryFactoryInfo; break;
                        case Step::ReadPrimaryCalibration:   expected = is_memory && address == MemoryPrimaryCalibration; break;
                        case Step::ReadSecondaryCalibration: expected = is_memory && address == MemorySecondaryCalibration; break;
                        case Step::ReadUserCalibration:      expected = is_memory && address == MemoryUserCalibration; break;
                        case Step::PairAddress:              expected = response.command == CommandPairing && response.subcommand == SubcommandPairingAddress; break;
                        case Step::PairKey:                  expected = response.command == CommandPairing && response.subcommand == SubcommandPairingKey; break;
                        case Step::PairConfirm:              expected = response.command == CommandPairing && response.subcommand == SubcommandPairingConfirm; break;
                        case Step::PairStore:                expected = response.command == CommandPairing && response.subcommand == SubcommandPairingStore; break;
                        case Step::SetLeds:                  expected = response.command == CommandLed; break;
                        case Step::SetFeatureMask:           expected = response.command == CommandFeature && response.subcommand == SubcommandFeatureMask; break;
                        case Step::SetUpVibration:           expected = response.command == CommandVibration && response.subcommand == SubcommandVibrationData; break;
                        case Step::PlayConnected:            expected = response.command == CommandVibration && response.subcommand == SubcommandPlaySample; break;
                        case Step::EnableFeatures:           expected = response.command == CommandFeature && response.subcommand == SubcommandFeatureEnable; break;
                        default: break;
                    }

                    if (!expected) {
                        return;
                    }
                    if (is_memory) {
                        this->HandleMemory(address, memory, memory_size);
                    }
                    if (m_step == Step::PairStore) {
                        log::Write("[%zu] the controller will remember this console", m_index);
                        Remember(m_address);
                    }
                    this->Advance();
                }

                /* Called often; does nothing unless a new report has arrived. */
                void PollInput() {
                    u8 data[sizeof(InputSlot::data)];
                    size_t size;
                    {
                        InputSlot &slot = g_inputs[m_index];
                        std::scoped_lock lk(slot.lock);
                        if (!slot.fresh) {
                            return;
                        }
                        slot.fresh = false;
                        size = slot.size;
                        std::memcpy(data, slot.data, size);
                    }
                    this->OnInput(data, size);
                }

                void RequestPowerInfo(s64 now) {
                    if (m_step != Step::Running || now < m_next_power_read || m_power_failures >= 3) {
                        return;
                    }
                    m_next_power_read = now + (m_power_known ? 60'000 : 10'000);
                    const BtdrvGattId service = MakeGattId(ServiceUuid), characteristic = MakeGattId(GetNativeReportUuid(m_pid));
                    const Result rc = btdrvReadGattCharacteristic(m_conn_id, true, &service, &characteristic, 0);
                    if (R_FAILED(rc)) {
                        log::Write("[%zu] battery level request failed: 0x%x", m_index, rc.GetValue());
                    }
                }

                void OnCharacteristicRead(u32 result, const u8 *data, size_t size) {
                    PowerInfo power;
                    if (result != 0 || !ParsePowerInfo(data, size, &power)) {
                        ++m_power_failures;
                        log::Write("[%zu] battery level not available: 0x%x, %zu bytes", m_index, result, size);
                        return;
                    }
                    if (!m_power_known || power.level != m_power.level || power.charging != m_power.charging) {
                        log::Write("[%zu] battery level=%d charging=%d (raw 0x%02x)", m_index, power.level, power.charging, data[1]);
                    }
                    m_power = power;
                    m_power_known = true;
                }

                void LogStatistics(s64 now) {
                    if (m_step != Step::Running || now < m_next_statistics) {
                        return;
                    }
                    InputSlot &slot = g_inputs[m_index];
                    u32 received, replaced; s64 gap, silence;
                    {
                        std::scoped_lock lk(slot.lock);
                        received = std::exchange(slot.received, 0);
                        replaced = std::exchange(slot.replaced, 0);
                        gap      = std::exchange(slot.max_gap_ms, 0);
                        silence  = now - slot.last_ms;
                    }
                    /* Often at first, then just enough to see what happened before a problem. */
                    const bool unusual = received == 0 || gap > 200;
                    if (m_statistics_count++ < 5 || unusual || m_statistics_count % 5 == 0) {
                        log::Write("[%zu] last 2s: %u reports, %u skipped, longest gap %lldms, last one %lldms ago", m_index, received, replaced, static_cast<long long>(gap), static_cast<long long>(silence));
                    }
                    m_next_statistics = now + 2'000;
                }

                void OnInput(const u8 *data, size_t size) {
                    InputReport report;
                    if (!ParseInputReport05(data, size, &report)) {
                        if (m_report_count == 0) {
                            log::WriteHex("short input report", data, size);
                        }
                        return;
                    }

                    if (m_report_count++ == 0) {
                        log::WriteHex("first input report", data, size);
                        if (m_step == Step::SubscribeInput) {
                            this->Begin(Step::Running);
                        }
                    }

                    if (report.buttons != m_last_buttons) {
                        /* Only the first few presses are logged; that's enough to verify the mapping. */
                        if (m_logged_presses < 40) {
                            ++m_logged_presses;
                            log::Write("[%zu] buttons=%08x left=%03x,%03x right=%03x,%03x battery=%umV", m_index, report.buttons, report.left.x, report.left.y, report.right.x, report.right.y, report.battery_mv);
                        }
                        m_last_buttons = report.buttons;
                    }

                    if (const bool pressed = (report.buttons & Button_C) != 0; std::exchange(m_c_pressed, pressed) != pressed && pressed && IsRumbleEnabled()) {
                        const size_t mode = (g_vibration_mode + 1) % util::size(VibrationModes);
                        g_vibration_mode = mode;
                        m_test_next  = NowMs();
                        m_test_step  = 0;
                        m_test_steps = (mode + 1) * TapSteps;
                        log::Write("[%zu] rumble mode %zu: %s", m_index, mode + 1, VibrationModes[mode].name);
                    }
                    if (m_dropped) {
                        constexpr u32 AnyButton = 0x03ffffff;
                        const bool pressed = (report.buttons & AnyButton) != 0;
                        m_released = m_released || !pressed;
                        if (pressed && m_released && NowMs() >= m_attach_after) {
                            this->AttachDevice();
                        }
                    }
                    if (m_native != nullptr) {
                        m_native->Update(report);
                    } else if (m_attached) {
                        this->UpdateState(report);
                    }
                }

                HiddbgHdlsHandle GetHandle() const { return m_handle; }
                bool IsAttached() const { return m_attached; }

                /* Things a regular controller is told by the system. */
                void UpdateNative() {
                    if (m_native != nullptr) {
                        this->SetLights(m_native->GetLights());
                    }
                    if (g_disconnect_requests[m_index].exchange(false) && m_native != nullptr) {
                        this->Abort("the system asked for it");
                    }
                }

                void SetLights(u8 lights) {
                    lights &= 0xf;
                    if (m_step != Step::Running || lights == 0 || lights == m_lights) {
                        return;
                    }
                    m_lights = lights;
                    m_player = GetPlayerFromLights(lights);
                    u8 command[MaxCommandSize];
                    const size_t size = BuildSetLeds(command, lights);
                    const Result rc = this->Write(CommandUuid, command, size);
                    log::Write("[%zu] player lights %x, player %d: 0x%x", m_index, lights, m_player + 1, rc.GetValue());
                }

                /* A few taps, shaped like one of the Switch 2's own but stronger. */
                static constexpr int TapSteps = 60, TapStepMs = 5;
                void UpdateTest(vibration::Queue *motors, s64 now) {
                    constexpr Vibration Tap[] = {
                        { 1540, 510, 415, 478 }, { 5130, 6150, 406, 499 }, { 13070, 8710, 409, 469 }, { 16400, 6660, 391, 463 }, { 11020, 2820, 379, 451 }, { 8710, 510, 373, 451 }, { 3070, 510, 355, 478 }, {},
                    };
                    while (m_test_step < m_test_steps && now >= m_test_next) {
                        if (const size_t step = m_test_step % TapSteps; step < util::size(Tap)) {
                            motors[0].Push(Tap[step], now);
                            motors[1].Push(Tap[step], now);
                        }
                        m_test_next += TapStepMs;
                        ++m_test_step;
                    }
                }

                void UpdateVibration(s64 now) {
                    if (m_step != Step::Running || !IsRumbleEnabled() || (m_native == nullptr && (!m_attached || m_player < 0 || m_player >= static_cast<int>(MaxPlayers)))) {
                        return;
                    }

                    vibration::Packet packet;
                    {
                        std::scoped_lock lk(m_native != nullptr ? m_native->GetVibrationLock() : g_vibration_lock);
                        vibration::Queue *motors = m_native != nullptr ? m_native->GetMotors() : g_vibration[m_player];
                        this->UpdateTest(motors, now);
                        const auto &mode = CountLinks() > 2 ? VibrationModeMany : VibrationModes[g_vibration_mode];
                        const bool send = m_vibration.GetNext(std::addressof(packet), m_pid != ProductIdJoyCon2Right ? std::addressof(motors[0]) : nullptr, m_pid != ProductIdJoyCon2Left ? std::addressof(motors[1]) : nullptr, mode, now);
                        if (m_vibration.IsActive() || m_test_step < m_test_steps || motors[0].GetCount() > 0 || motors[1].GetCount() > 0) {
                            g_vibrating = true;
                        }
                        if (!send) {
                            return;
                        }
                        ++g_vibration_packets;
                        g_vibration_samples += packet.count;
                    }

                    u8 report[VibrationReportSize];
                    BuildVibrationReport(report, m_pid, m_vibration_sequence++, packet.left, packet.right, packet.count);
                    const Result rc = this->Write(GetVibrationUuid(m_pid), report, sizeof(report));
                    if (R_FAILED(rc) && m_vibration_errors++ < 5) {
                        log::Write("[%zu] vibration not sent: 0x%x", m_index, rc.GetValue());
                    }
                }

                /* Time since the last input report. */
                s64 GetSilence(s64 now) const {
                    InputSlot &slot = g_inputs[m_index];
                    std::scoped_lock lk(slot.lock);
                    return slot.last_ms != 0 ? now - slot.last_ms : 0;
                }

                /* Whether a controller we think is connected must have lost its connection, given that it's calling out for one. */
                bool IsStale(s64 now) const { return m_step == Step::Running && this->GetSilence(now) >= SilenceSuspectMs; }

                void Tick(s64 now) {
                    if (m_step == Step::Idle) {
                        return;
                    }

                    if (m_step == Step::Running) {
                        if (!m_interval_requested && now >= m_step_start + 1'000) {
                            /* What we asked for when connecting doesn't seem to be used, so ask again now that there's a connection. */
                            m_interval_requested = true;
                            const BtdrvBleConnectionParameter param = MakeParameters(FastInterval);
                            const Result rc = btdrvSetBleConnectionParameter(m_address, &param, true);
                            log::Write("[%zu] asked for a connection interval of %u: 0x%x", m_index, FastInterval, rc.GetValue());
                        }
                        /* We aren't always told about a lost connection. */
                        if (const s64 silence = this->GetSilence(now); silence >= SilenceTimeoutMs) {
                            log::Write("[%zu] nothing received for %lldms after %u reports", m_index, static_cast<long long>(silence), m_report_count);
                            this->Abort("the controller went silent");
                        }
                        return;
                    }

                    if (m_step == Step::Discover) {
                        if (now >= m_next_probe) {
                            this->Probe(now);
                        }
                        if (m_step == Step::Discover && now >= m_deadline) {
                            this->Abort("the controller's services never showed up");
                        }
                        return;
                    }

                    if (now < m_deadline) {
                        return;
                    }

                    if (m_step == Step::Connecting) {
                        ++g_connect_timeouts;
                        g_connect_failed = true;
                        g_extend_scan = true;
                        this->Abort("connection timed out");
                    } else if (m_attempts < StepAttempts) {
                        log::Write("[%zu] %s: no answer, retrying", m_index, StepNames[static_cast<u8>(m_step)]);
                        this->Issue();
                    } else if (m_step == Step::SubscribeInput) {
                        this->Abort("no input reports arrived");
                    } else if (m_step >= Step::PairAddress && m_step <= Step::PairStore) {
                        /* Never store a half-finished exchange. */
                        log::Write("[%zu] %s: no answer, the controller won't remember this console", m_index, StepNames[static_cast<u8>(m_step)]);
                        this->Begin(Step::SetLeds);
                    } else {
                        /* Everything else only affects calibration, colours or lights, so carry on without it. */
                        log::Write("[%zu] %s: no answer, skipping", m_index, StepNames[static_cast<u8>(m_step)]);
                        this->Advance();
                    }
                }

            private:
                u32 m_logged_presses = 0;
                u32 m_statistics_count = 0;
                s64 m_next_statistics = 0;
                /* Full until we know better, rather than a false low battery warning. */
                PowerInfo m_power = { false, false, 4 };
                bool m_power_known = false;
                int m_power_failures = 0;
                bool m_interval_requested = false;

                static BtdrvBleConnectionParameter MakeParameters(u16 interval) {
                    return { .min_conn_interval = interval, .max_conn_interval = interval, .min_ce_length = 4, .max_ce_length = 6, .slave_latency = 0, .supervision_tout = 300 };
                }
                s64 m_next_power_read = 0;

                bool IsSubscribeStep() const {
                    return m_step == Step::SubscribeResponse || m_step == Step::SubscribeExtResponse || m_step == Step::SubscribeInput;
                }

                void EnterStep(Step step, s64 timeout_ms) {
                    m_step       = step;
                    m_attempts   = 0;
                    m_step_start = NowMs();
                    m_deadline   = m_step_start + timeout_ms;
                }

                void Advance() {
                    Step next = static_cast<Step>(static_cast<u8>(m_step) + 1);
                    if (next == Step::ReadSecondaryCalibration && m_pid != ProductIdProController2) {
                        next = Step::ReadUserCalibration;
                    }
                    if (next == Step::PairAddress) {
                        if (m_new && IsRememberingEnabled()) {
                            FetchHostAddress();
                        }
                        if (!m_new || !IsRememberingEnabled() || !g_host_address_known) {
                            next = Step::SetLeds;
                        }
                    }
                    if ((next == Step::SetUpVibration || next == Step::PlayConnected) && !IsRumbleEnabled()) {
                        next = static_cast<Step>(static_cast<u8>(next) + 1);
                    }
                    this->Begin(next);
                }

                void Begin(Step step) {
                    this->EnterStep(step, step == Step::Discover ? DiscoveryTimeoutMs : StepTimeoutMs);
                    log::Write("[%zu] -> %s", m_index, StepNames[static_cast<u8>(step)]);
                    if (step == Step::Discover) {
                        m_probes = 0;
                        m_next_probe = m_step_start;
                    } else if (step == Step::Running) {
                        this->Attach();
                    } else {
                        this->Issue();
                    }
                }

                static u8 GetFeatures() {
                    return FeatureButtons | FeatureSticks | (IsMotionEnabled() ? FeatureMotion : 0) | (IsRumbleEnabled() ? FeatureRumble : 0);
                }

                void Issue() {
                    ++m_attempts;
                    m_deadline = NowMs() + (m_step == Step::SubscribeInput ? 3 * StepTimeoutMs : StepTimeoutMs);

                    u8 command[MaxCommandSize], random[16];
                    size_t size = 0;
                    Result rc = ResultSuccess();

                    switch (m_step) {
                        case Step::ConfigureMtu:             rc = btdrvConfigureAttMtu(m_conn_id, AttMtu); break;
                        case Step::SubscribeResponse:        rc = this->Subscribe(ResponseUuid); break;
                        case Step::SubscribeExtResponse:     rc = this->Subscribe(GetExtResponseUuid(m_pid)); break;
                        case Step::SubscribeInput:           rc = this->Subscribe(InputReport05Uuid); break;
                        case Step::ReadFactoryInfo:          size = BuildMemoryRead(command, MemoryFactoryInfo, MemoryReadSize); break;
                        case Step::ReadPrimaryCalibration:   size = BuildMemoryRead(command, MemoryPrimaryCalibration, MemoryReadSize); break;
                        case Step::ReadSecondaryCalibration: size = BuildMemoryRead(command, MemorySecondaryCalibration, MemoryReadSize); break;
                        case Step::ReadUserCalibration:      size = BuildMemoryRead(command, MemoryUserCalibration, MemoryReadSize); break;
                        case Step::PairAddress:              size = BuildPairingAddress(command, g_host_address); break;
                        case Step::PairKey:                  os::GenerateRandomBytes(random, sizeof(random)); size = BuildPairingKey(command, random); break;
                        case Step::PairConfirm:              os::GenerateRandomBytes(random, sizeof(random)); size = BuildPairingConfirm(command, random); break;
                        case Step::PairStore:                size = BuildPairingStore(command); break;
                        case Step::SetLeds:                  size = BuildSetLeds(command, 1u << m_index); break;
                        case Step::SetFeatureMask:           size = BuildFeatureCommand(command, SubcommandFeatureMask, GetFeatures()); break;
                        case Step::SetUpVibration:           size = BuildVibrationSetup(command); break;
                        case Step::PlayConnected:            size = BuildPlaySample(command, SampleConnected); break;
                        case Step::EnableFeatures:           size = BuildFeatureCommand(command, SubcommandFeatureEnable, GetFeatures()); break;
                        default: return;
                    }

                    if (size) {
                        rc = this->Write(CommandUuid, command, size);
                    }
                    if (R_FAILED(rc)) {
                        log::Write("[%zu] %s: request failed 0x%x", m_index, StepNames[static_cast<u8>(m_step)], rc.GetValue());
                    }
                }

                Result Write(const Uuid128 &uuid, const u8 *data, size_t size) {
                    const BtdrvGattId service = MakeGattId(ServiceUuid), characteristic = MakeGattId(uuid);
                    R_RETURN(btdrvWriteGattCharacteristic(m_conn_id, true, &service, &characteristic, data, size, 0, false));
                }

                Result Subscribe(const Uuid128 &uuid) {
                    const BtdrvGattId service = MakeGattId(ServiceUuid), characteristic = MakeGattId(uuid);
                    R_TRY(btdrvRegisterGattNotification(m_conn_id, true, &service, &characteristic));

                    const BtdrvGattId descriptor = MakeCccdId();
                    const u8 enable[2] = { 0x01, 0x00 };
                    R_RETURN(btdrvWriteGattDescriptor(m_conn_id, true, &service, &characteristic, &descriptor, enable, sizeof(enable), 0));
                }

                /* Service discovery has no completion event we can rely on, so ask for the characteristic we need until it's there. */
                void Probe(s64 now) {
                    m_next_probe = now + DiscoveryIntervalMs;
                    ++m_probes;

                    Result rc = ResultSuccess();
                    for (const bool little_endian : { true, false }) {
                        BtdrvGattId service = {}, found = {};
                        u8 property = 0;
                        service.uuid = MakeUuid(ServiceUuid, little_endian);
                        const BtdrvGattAttributeUuid filter = MakeUuid(InputReport05Uuid, little_endian);
                        rc = btdrvGetGattFirstCharacteristic(m_conn_id, &service, true, &filter, &property, &found);
                        if (R_SUCCEEDED(rc) && UuidEquals(found.uuid.uuid, found.uuid.size, InputReport05Uuid)) {
                            g_uuid_little_endian = little_endian;
                            log::Write("[%zu] services found after %d tries, uuid order=%s, property=0x%x", m_index, m_probes, little_endian ? "little" : "big", property);
                            this->Advance();
                            return;
                        }
                    }

                    /* Some system versions may only look when asked. */
                    if (m_probes == 6) {
                        const BtdrvGattAttributeUuid uuid = MakeUuid(ServiceUuid, true);
                        const Result service_result = btdrvGetGattService(m_conn_id, &uuid);
                        log::Write("[%zu] no services yet (0x%x), GetGattService=0x%x", m_index, rc.GetValue(), service_result.GetValue());
                    } else if (m_probes == 16) {
                        const Result attribute_result = btdrvGetGattAttribute(m_address, m_conn_id);
                        log::Write("[%zu] no services yet (0x%x), GetGattAttribute=0x%x", m_index, rc.GetValue(), attribute_result.GetValue());
                    }
                }

                void HandleMemory(u32 address, const u8 *data, size_t size) {
                    const bool is_right_joycon = m_pid == ProductIdJoyCon2Right;
                    StickCalibration &primary = is_right_joycon ? m_right_calibration : m_left_calibration;

                    if (address == MemoryFactoryInfo && size >= FactoryInfoGripColor + 3) {
                        const auto color = [&](size_t offset) -> u32 { return 0xff000000u | (data[offset + 2] << 16) | (data[offset + 1] << 8) | data[offset]; };
                        m_body_color   = color(FactoryInfoBodyColor);
                        m_button_color = color(FactoryInfoButtonColor);
                        m_grip_color   = color(FactoryInfoGripColor);
                    } else if (address == MemoryPrimaryCalibration && size >= FactoryCalibrationStick + 9) {
                        const bool ok = ParseStickCalibration(data + FactoryCalibrationStick, &primary);
                        log::Write("[%zu] primary stick calibration %s", m_index, ok ? "loaded" : "missing, using defaults");
                    } else if (address == MemorySecondaryCalibration && size >= FactoryCalibrationStick + 9) {
                        const bool ok = ParseStickCalibration(data + FactoryCalibrationStick, &m_right_calibration);
                        log::Write("[%zu] secondary stick calibration %s", m_index, ok ? "loaded" : "missing, using defaults");
                    } else if (address == MemoryUserCalibration) {
                        const bool user_primary   = ParseUserStickCalibration(data, size, false, &primary);
                        const bool user_secondary = m_pid == ProductIdProController2 && ParseUserStickCalibration(data, size, true, &m_right_calibration);
                        log::Write("[%zu] user stick calibration: primary=%d secondary=%d", m_index, user_primary, user_secondary);
                    }
                }

                bool AttachNative() {
                    if (!IsNativeModeEnabled() || m_pid != ProductIdProController2) {
                        return false;
                    }
                    if (!mitm::btm::condition::IsAvailable()) {
                        log::Write("[%zu] the system didn't ask for its controllers yet, using a virtual one", m_index);
                        return false;
                    }
                    auto native = std::make_shared<controller::Switch2ProController>(m_address, m_left_calibration, m_right_calibration);
                    const Result rc = controller::AttachVirtualHandler(native);
                    log::Write("[%zu] added to the system's list of controllers: 0x%x", m_index, rc.GetValue());
                    if (R_FAILED(rc)) {
                        return false;
                    }
                    m_native = std::move(native);
                    return true;
                }

                void Attach() {
                    if (this->AttachNative()) {
                        g_extend_scan = true;
                        return;
                    }
                    Result rc = EnsureHdls();
                    if (R_FAILED(rc)) {
                        log::Write("[%zu] hid:dbg setup failed: 0x%x", m_index, rc.GetValue());
                        this->Abort("couldn't create virtual controllers");
                        return;
                    }
                    if (!this->AttachDevice()) {
                        this->Abort("couldn't create virtual controller");
                        return;
                    }
                    g_extend_scan = true;
                }

                bool AttachDevice() {
                    HiddbgHdlsDeviceInfo info = {};
                    info.deviceType         = m_pid == ProductIdJoyCon2Left ? HidDeviceType_JoyLeft2 : m_pid == ProductIdJoyCon2Right ? HidDeviceType_JoyRight1 : HidDeviceType_FullKey3;
                    info.npadInterfaceType  = HidNpadInterfaceType_Bluetooth;
                    info.singleColorBody    = m_body_color;
                    info.singleColorButtons = m_button_color;
                    info.colorLeftGrip      = m_grip_color;
                    info.colorRightGrip     = m_grip_color;

                    const Result rc = hiddbgAttachHdlsVirtualDevice(&m_handle, &info);
                    log::Write("[%zu] attach virtual controller: 0x%x", m_index, rc.GetValue());
                    m_attach_after = NowMs() + 500;
                    if (R_FAILED(rc)) {
                        return false;
                    }
                    m_attached = true;
                    m_dropped  = false;
                    m_lights   = 0;
                    m_player   = -1;
                    m_last_state_result = ResultSuccess();
                    return true;
                }

                void UpdateMotion(const InputReport &report, HiddbgHdlsState *state) {
                    /* The controller counts in milliseconds. Its own clock is better than ours, since reports arrive in bursts. */
                    const u32 elapsed = std::exchange(m_motion_started, true) ? report.counter - m_motion_last : 0;
                    m_motion_last = report.counter;

                    /* Make sure that it really is milliseconds. */
                    const s64 now = os::GetSystemTick().ToTimeSpan().GetMicroSeconds();
                    if (m_clock_checked == 0 || now > m_clock_checked + 10'000'000) {
                        m_clock_checked = now;
                        m_clock_count   = report.counter;
                    } else if (now >= m_clock_checked + 2'000'000) {
                        const u32 count = report.counter - m_clock_count;
                        const u32 unit  = count > 0 ? static_cast<u32>((now - m_clock_checked) / count) : 0;
                        const u32 used  = unit >= 900 && unit <= 1'100 ? 1'000 : unit >= 1 && unit <= 100'000 ? unit : m_clock_unit;
                        if (std::abs(static_cast<s32>(used - m_clock_unit)) * 10 > static_cast<s32>(m_clock_unit)) {
                            log::Write("[%zu] the controller counts in units of %u us", m_index, used);
                            m_clock_unit = used;
                        }
                        m_clock_checked = now;
                        m_clock_count   = report.counter;
                    }

                    if (!IsMotionEnabled() || !report.has_motion) {
                        return;
                    }
                    const auto sample = m_motion.Update(report.accel, report.gyro, elapsed < 100'000 / m_clock_unit ? elapsed * m_clock_unit : 0);

                    /* The system accepts this, but doesn't seem to pass it on to games. That's why they also get it from us directly. */
                    state->six_axis_sensor_acceleration = { sample.acceleration[0], sample.acceleration[1], sample.acceleration[2] };
                    state->six_axis_sensor_angle        = { sample.angle[0], sample.angle[1], sample.angle[2] };
                    state->attribute = HiddbgHdlsAttribute_HasVirtualSixAxisSensorAcceleration | HiddbgHdlsAttribute_HasVirtualSixAxisSensorAngle;
                    if (m_player >= 0) {
                        using mitm::hid::Sensor;
                        mitm::hid::shared_memory::AddMotion(m_player, m_pid == ProductIdJoyCon2Left ? Sensor::JoyLeft : m_pid == ProductIdJoyCon2Right ? Sensor::JoyRight : Sensor::FullKey, sample);
                    }
                }

                void UpdateState(const InputReport &report) {
                    struct Mapping { u32 from; u64 to; };
                    static constexpr Mapping Mappings[] = {
                        { Button_A,       HidNpadButton_A       }, { Button_B,       HidNpadButton_B       },
                        { Button_X,       HidNpadButton_X       }, { Button_Y,       HidNpadButton_Y       },
                        { Button_StickL,  HidNpadButton_StickL  }, { Button_StickR,  HidNpadButton_StickR  },
                        { Button_L,       HidNpadButton_L       }, { Button_R,       HidNpadButton_R       },
                        { Button_ZL,      HidNpadButton_ZL      }, { Button_ZR,      HidNpadButton_ZR      },
                        { Button_Plus,    HidNpadButton_Plus    }, { Button_Minus,   HidNpadButton_Minus   },
                        { Button_Left,    HidNpadButton_Left    }, { Button_Up,      HidNpadButton_Up      },
                        { Button_Right,   HidNpadButton_Right   }, { Button_Down,    HidNpadButton_Down    },
                        { Button_LeftSL,  HidNpadButton_LeftSL  }, { Button_LeftSR,  HidNpadButton_LeftSR  },
                        { Button_RightSL, HidNpadButton_RightSL }, { Button_RightSR, HidNpadButton_RightSR },
                        { Button_Home,    HiddbgNpadButton_Home }, { Button_Capture, HiddbgNpadButton_Capture },
                    };

                    HiddbgHdlsState state = {};
                    for (const auto &mapping : Mappings) {
                        if (report.buttons & mapping.from) {
                            state.buttons |= mapping.to;
                        }
                    }

                    if (m_pid != ProductIdJoyCon2Right) {
                        const Stick stick = NormalizeStick(report.left, m_left_calibration);
                        state.analog_stick_l = { stick.x, stick.y };
                    }
                    if (m_pid != ProductIdJoyCon2Left) {
                        const Stick stick = NormalizeStick(report.right, m_right_calibration);
                        state.analog_stick_r = { stick.x, stick.y };
                    }
                    state.battery_level = m_power.level;
                    state.flags = (m_power.powered ? BIT(0) : 0) | (m_power.charging ? BIT(1) : 0);

                    this->UpdateMotion(report, &state);

                    const Result rc = hiddbgSetHdlsState(m_handle, &state);
                    if (rc.GetValue() != m_last_state_result.GetValue()) {
                        log::Write("[%zu] set state: 0x%x", m_index, rc.GetValue());
                        m_last_state_result = rc;
                    }
                    if (R_FAILED(rc)) {
                        log::Write("[%zu] the system dropped the virtual controller, press a button to bring it back", m_index);
                        m_attached = false;
                        m_dropped  = true;
                        m_released = false;
                    }
                }
        };

        constinit Controller g_controllers[MaxControllers];

        size_t CountLinks() {
            return std::count_if(std::begin(g_controllers), std::end(g_controllers), [](const Controller &c) { return !c.IsIdle(); });
        }

        class Manager {
            private:
                bool m_data_path_registered = false;
                s64 m_register_deadline = 0;
                s64 m_retry_after = 0;
                s64 m_scan_retry_after = 0, m_scan_started = 0;
                int m_busy_count = 0;
                u32 m_last_call = 0, m_repeats = 0;
                s64 m_started = 0, m_listen_until = 0;
                bool m_listening = false, m_was_awake = true;
                s64 m_next_player_update = 0, m_next_vibration_log = 0;
                bool m_logged_vibration = false;
                u32 m_scan_results = 0;

                int m_register_attempts = 0;
                bool m_logged_clients = false;
                u32 m_withheld = 0, m_traced = 0;

                static const char *GetSystemCallName(u32 command) {
                    switch (command) {
                        case 2:  return "EnableBluetooth";
                        case 3:  return "DisableBluetooth";
                        case 8:  return "StartInquiry";
                        case 9:  return "StopInquiry";
                        case 47: return "EnableBle";
                        case 48: return "DisableBle";
                        case 55: return "StartBleScan";
                        case 56: return "StopBleScan";
                        case 57: return "AddBleScanFilterCondition";
                        case 58: return "DeleteBleScanFilterCondition";
                        case 59: return "DeleteBleScanFilter";
                        case 60: return "ClearBleScanFilters";
                        case 98: return "SetBleScanParameter";
                        case 61: return "EnableBleScanFilter";
                        default: return "?";
                    }
                }
                bool m_prefer_borrowed = false;

            public:
                void Start() {
                    m_started = NowMs();
                    if (IsRememberingEnabled()) {
                        storage::Load(&g_known);
                        FetchHostAddress();
                        log::Write("known controllers: %u", g_known.count);
                    }
                }

                void Tick() {
                    const s64 now = NowMs();

                    if (g_ble_lost.exchange(false)) {
                        CloseAll("the console switched Bluetooth LE off");
                        m_data_path_registered = false;
                        m_logged_clients = false;
                    }
                    if (const bool awake = g_awake; awake != m_was_awake) {
                        m_was_awake = awake;
                        log::Write(awake ? "the console woke up" : "the console is going to sleep or shutting down");
                        if (!awake) {
                            if (g_scanning) {
                                this->StopScan();
                            }
                            CloseAll("the console is going to sleep");
                            if (g_inquiry == Inquiry::Ours) {
                                EndTurn(now);
                            }
                            g_sleep_ready_event.Signal();
                        }
                        /* Give the system time to set up Bluetooth again. */
                        g_last_system_call = now;
                    }
                    if (!m_was_awake) {
                        return;
                    }

                    for (auto &controller : g_controllers) {
                        controller.Tick(now);
                        controller.LogStatistics(now);
                        controller.RequestPowerInfo(now);
                    }

                    if (now >= m_next_player_update) {
                        m_next_player_update = now + PlayerUpdateMs;
                        UpdatePlayers();
                    }
                    if (now >= m_next_vibration_log) {
                        m_next_vibration_log = now + 30'000;
                        mitm::hid::shared_memory::LogMotion();
                        const u32 low = g_vibration_strongest_low.exchange(0), high = g_vibration_strongest_high.exchange(0);
                        if (low != 0 || high != 0) {
                            log::Write("strongest vibration asked for in 30s: low=%u%% high=%u%%", low * 100 / 0xffff, high * 100 / 0xffff);
                        }
                        LogVibration();
                    }
                    if (const u32 calls = g_vibration_calls; calls > 0 && !m_logged_vibration) {
                        m_logged_vibration = true;
                        log::Write("a game is using vibration");
                    }

                    if (g_extend_scan.exchange(false)) {
                        m_listen_until = now + ListenAfterConnectMs;
                    }

                    if (g_connect_failed.exchange(false)) {
                        m_prefer_borrowed = !m_prefer_borrowed;
                    }

                    if (const u32 dropped = g_queue.TakeDropped(); dropped > 0) {
                        log::Write("dropped %u events", dropped);
                    }

                    if (g_registering && now >= m_register_deadline) {
                        log::Write("GATT client registration timed out");
                        g_registering = false;
                        m_retry_after = now + RegisterTimeoutMs;
                    }

                    /* Sleep mode may have silently invalidated our registration, so start over if connecting keeps failing. */
                    if (g_connect_timeouts >= 2) {
                        if (g_client_if != InvalidClientIf) {
                            const Result rc = btdrvUnregisterGattClient(g_client_if);
                            log::Write("repeated connection timeouts, registering again: 0x%x", rc.GetValue());
                            g_client_if = InvalidClientIf;
                        }
                        m_register_attempts = 0;
                        g_connect_timeouts = 0;
                    }

                    /* Besides looking for new controllers, listen for known ones that are calling us. */
                    if (g_inquiry == Inquiry::Ours) {
                        const s64 elapsed = now - g_inquiry_started;
                        if (g_turn_cancelled || elapsed >= MaxTurnMs || (elapsed >= TurnMs && !IsAnySettingUp())) {
                            if (g_scanning) {
                                this->StopScan();
                            }
                            EndTurn(now);
                        }
                    } else if (g_inquiry == Inquiry::System && now >= g_inquiry_started + StuckInquiryMs) {
                        log::Write("the console's search never ended");
                        g_inquiry = Inquiry::None;
                    }

                    const bool searching  = g_inquiry == Inquiry::Ours;
                    const bool listening  = !searching && this->WantListen(now);
                    const bool want_scan  = g_ble_enabled && g_inquiry != Inquiry::System && (searching || listening) && this->CanConnect();
                    if (listening != m_listening) {
                        m_listening = listening;
                        log::Write(listening ? "listening for known controllers" : "no longer listening for known controllers");
                    }
                    if (want_scan) {
                        if (!m_logged_clients) {
                            this->LogClients();
                        }
                        if (g_client_if == InvalidClientIf && !g_registering && now >= m_retry_after) {
                            this->Register(now);
                        }
                    }

                    if (g_scanning && (!want_scan || now >= m_scan_started + RescanMs)) {
                        this->StopScan();
                    } else if (want_scan && !g_scanning && !g_registering && now >= m_scan_retry_after) {
                        this->StartScan(now);
                    }
                }

                void HandleEvent(const Event &event) {
                    if (event.op_type == OpTypeWithheld) {
                        if (m_withheld++ < 30) {
                            log::Write("kept event type=%u for unknown conn_id=%u away from the system", static_cast<u32>(event.type), event.conn_id);
                        }
                        return;
                    }

                    if (event.op_type >= OpTypeCoreEvent) {
                        /* The system sometimes repeats the same request many times over. */
                        const u32 call = event.op_type == OpTypeSystemCall ? event.value : 0;
                        m_repeats   = call != 0 && call == m_last_call ? m_repeats + 1 : 0;
                        m_last_call = call;
                        if (m_repeats >= 5) {
                            if (m_repeats == 5) {
                                log::Write("(more of the same)");
                            }
                            return;
                        }
                        if (m_traced++ < 2000) {
                            switch (event.op_type) {
                                case OpTypeCoreEvent:  log::Write("system core event type=%u detail=0x%x%s", event.value, event.result, event.status ? ", ours, withheld" : ""); break;
                                case OpTypeHidEvent:   log::Write("system hid event type=%u detail=0x%x%s", event.value, event.result, event.status ? ", ours, withheld" : ""); break;
                                case OpTypeSystemCall: log::Write("system called %s: 0x%x%s", GetSystemCallName(event.value), event.result, event.status ? ", handled by us" : ""); break;
                                case OpTypeInquiry:    log::Write("the console's own search has %s", event.status ? "started" : "ended"); break;
                                case OpTypeUnread:     log::Write("the system didn't pick up BLE event type=%u, moving on", event.value); break;
                                default: break;
                            }
                        }
                        return;
                    }

                    switch (event.type) {
                        case BtdrvBleEventType_ClientRegistration:
                            log::Write("GATT client registered: result=0x%x status=%u client_if=%u", event.result, event.status, event.client_if);
                            break;

                        case BtdrvBleEventType_ScanResult:
                            this->HandleScanResult(event);
                            break;

                        case BtdrvBleEventType_ClientConnection:
                            this->HandleConnection(event);
                            break;

                        case BtdrvBleEventType_ClientConfigureMtu:
                            if (auto *controller = Find(event.conn_id)) {
                                controller->OnMtuConfigured(event.value);
                            }
                            break;

                        case BtdrvBleEventType_ConnectionUpdate:
                            log::Write("connection interval is now %u (x1.25ms), result=0x%x conn_id=%u", event.value, event.result, event.conn_id);
                            break;

                        case BtdrvBleEventType_ClientNotify:
                            if (auto *controller = Find(event.conn_id)) {
                                this->HandleNotify(controller, event);
                            }
                            break;

                        default:
                            log::Write("event type=%u result=0x%x conn_id=%u value=0x%x", static_cast<u32>(event.type), event.result, event.conn_id, event.value);
                            break;
                    }
                }

            private:
                static bool HasLinks() {
                    return std::any_of(std::begin(g_controllers), std::end(g_controllers), [](const Controller &c) { return !c.IsIdle(); });
                }

                static bool IsAnySettingUp() {
                    return std::any_of(std::begin(g_controllers), std::end(g_controllers), [](const Controller &c) { return c.IsSettingUp(); });
                }

                /* Hands over to the system, which starts another search right away unless the user has left the pairing screen. */
                static void EndTurn(s64 now) {
                    g_inquiry_ended = now;
                    g_inquiry = Inquiry::None;
                    log::Write("our turn to search is over");
                    bluetooth::core::InjectInquiryStatus(false, 0);
                }

                static void LogVibration() {
                    static constinit TracedVibration s_trace[util::size(g_trace)];
                    static constinit u32 s_calls = 0;
                    u32 merged = 0, packets, samples;
                    size_t count = 0;
                    {
                        std::scoped_lock lk(g_vibration_lock);
                        for (const auto &player : g_vibration) {
                            merged += player[0].GetMerged() + player[1].GetMerged();
                        }
                        packets = g_vibration_packets.exchange(0);
                        samples = g_vibration_samples.exchange(0);
                        if (g_trace_count == util::size(g_trace) && g_traces < MaxTraces) {
                            count = std::exchange(g_trace_count, 0);
                            ++g_traces;
                            std::copy(std::begin(g_trace), std::end(g_trace), std::begin(s_trace));
                        }
                    }
                    const u32 calls = g_vibration_calls;
                    if (packets > 0) {
                        log::Write("vibration in 30s: asked for %u times, sent %u packets with %u samples, merged %u so far, mode %zu", calls - s_calls, packets, samples, merged, g_vibration_mode + 1);
                    }
                    s_calls = calls;
                    /* Time, motor, then strength and pitch of the low and high band. */
                    for (size_t i = 0; i < count; i += 6) {
                        char line[256];
                        size_t length = 0;
                        for (size_t k = i; k < std::min(i + 6, count) && length < sizeof(line); ++k) {
                            const auto &t = s_trace[k];
                            length += std::snprintf(line + length, sizeof(line) - length, " %u%c:%u@%u,%u@%u", t.ms, t.motor == 0 ? 'L' : 'R', t.value.low * 1000u / 0xffff, t.value.low_pitch, t.value.high * 1000u / 0xffff, t.value.high_pitch);
                        }
                        log::Write("vibration example:%s", line);
                    }
                }

                /* Finds out which player each controller belongs to. */
                static void UpdatePlayers() {
                    if (std::none_of(std::begin(g_controllers), std::end(g_controllers), [](const Controller &c) { return c.IsAttached(); })) {
                        return;
                    }
                    static constinit HiddbgHdlsStateList s_list = {};
                    if (R_FAILED(hiddbgDumpHdlsStates(g_hdls_session, &s_list))) {
                        return;
                    }
                    for (s32 i = 0; i < std::min<s32>(s_list.total_entries, util::size(s_list.entries)); ++i) {
                        for (auto &controller : g_controllers) {
                            if (controller.IsAttached() && controller.GetHandle().handle == s_list.entries[i].handle.handle) {
                                controller.SetLights(s_list.entries[i].state.indicator);
                            }
                        }
                    }
                }

                static void CloseAll(const char *reason) {
                    for (auto &controller : g_controllers) {
                        if (!controller.IsIdle()) {
                            controller.Abort(reason);
                        }
                    }
                }

                bool WantListen(s64 now) const {
                    if (!IsRememberingEnabled() || !g_host_address_known || now < m_started + ListenStartMs || now < g_last_system_call + ListenQuietMs) {
                        return false;
                    }
                    /* The system comes first if it needs the scanner for itself, or is about to start its next search. */
                    if (g_system_scanning || g_inquiry != Inquiry::None || (g_inquiry_ended != 0 && now < g_inquiry_ended + ListenQuietMs)) {
                        return false;
                    }
                    /* Listening takes radio time away from connected controllers, so don't go on forever once there is one. */
                    if (HasLinks() && now >= m_listen_until) {
                        return false;
                    }
                    for (size_t i = 0; i < g_known.count; ++i) {
                        bluetooth::Address address;
                        std::memcpy(&address, g_known.addresses[i], sizeof(address));
                        if (std::none_of(std::begin(g_controllers), std::end(g_controllers), [&](const Controller &c) { return c.HasAddress(address); })) {
                            return true;
                        }
                    }
                    return false;
                }

                static Controller *Find(u32 conn_id) {
                    for (auto &controller : g_controllers) {
                        if (controller.IsConnection(conn_id)) {
                            return &controller;
                        }
                    }
                    return nullptr;
                }

                /* One controller is set up at a time, which keeps the radio and the log readable. */
                static bool CanConnect() {
                    bool has_free_slot = false;
                    for (const auto &controller : g_controllers) {
                        if (controller.IsSettingUp()) {
                            return false;
                        }
                        has_free_slot = has_free_slot || controller.IsIdle();
                    }
                    return has_free_slot;
                }

                /* Everything here is purely diagnostic. */
                void LogClients() {
                    m_logged_clients = true;
                    log::Write("system GATT clients: %zu, last ones: %u %u %u %u", GetSystemClientCount(), GetBorrowedClient(0), GetBorrowedClient(1), GetBorrowedClient(2), GetBorrowedClient(3));
                }

                void Register(s64 now) {
                    if (!m_data_path_registered) {
                        /* Notifications for a service are only delivered once it's assigned to an event path. */
                        const BtdrvGattAttributeUuid little = MakeUuid(ServiceUuid, true), big = MakeUuid(ServiceUuid, false);
                        const Result little_result = btdrvRegisterGattManagedDataPath(&little);
                        const Result big_result    = btdrvRegisterGattManagedDataPath(&big);
                        log::Write("register data path: 0x%x 0x%x", little_result.GetValue(), big_result.GetValue());
                        m_data_path_registered = R_SUCCEEDED(little_result) || R_SUCCEEDED(big_result);
                    }

                    /* The system's own clients are there to be used. After a restart of Bluetooth they take a moment to come back. */
                    if (g_seen_system_clients && (GetSystemClientCount() > 0 || now < g_last_system_call + 15'000)) {
                        return;
                    }
                    if (m_register_attempts >= 3) {
                        return;
                    }

                    BtdrvGattAttributeUuid uuid = MakeUuid(ClientUuid, true);
                    if (m_register_attempts == 1) {
                        uuid = {};
                        uuid.size = 2;
                        uuid.uuid[0] = 0x32;
                        uuid.uuid[1] = 0x53;
                    } else if (m_register_attempts == 2) {
                        const Result rc = btdrvEnableBle();
                        log::Write("enable BLE: 0x%x", rc.GetValue());
                    }
                    ++m_register_attempts;

                    g_registering = true;
                    m_register_deadline = now + RegisterTimeoutMs;
                    const Result rc = btdrvRegisterGattClient(&uuid);
                    log::Write("register GATT client, attempt %d: 0x%x", m_register_attempts, rc.GetValue());
                    if (R_FAILED(rc)) {
                        g_registering = false;
                        m_retry_after = now + 1'000;
                    }
                }

                /* From setting g_scanning until clearing it, the system's own scan requests are only noted, not carried out. */
                void StartScan(s64 now) {
                    m_scan_results   = 0;
                    g_advertisements = 0;
                    g_scan_samples   = 0;
                    g_used_scanner   = true;
                    g_scanning       = true;
                    m_scan_started   = now;
                    if (g_inquiry == Inquiry::System) {
                        /* The system got in first. */
                        g_scanning = false;
                        return;
                    }

                    const bool shared = g_system_scanning;
                    if (shared) {
                        static_cast<void>(btdrvStopBleScan());
                    }
                    const Result filter_result = EnableFilter(false);
                    Result rc = btdrvStartBleScan();
                    Result stop_result = ResultSuccess();
                    if (R_SUCCEEDED(rc)) {
                        m_busy_count = 0;
                    } else if (!shared && ++m_busy_count >= 4) {
                        /* Most likely a scan is running that we don't know about. If so, take note so it's started again afterwards. */
                        const Result first_result = rc;
                        stop_result = btdrvStopBleScan();
                        rc = btdrvStartBleScan();
                        log::Write("scanner busy (0x%x), stopped it: 0x%x", first_result.GetValue(), stop_result.GetValue());
                        if (R_SUCCEEDED(rc)) {
                            g_system_scanning = true;
                        }
                    }

                    log::Write("start scan: filter=0x%x scan=0x%x, system was scanning=%d filter=%d", filter_result.GetValue(), rc.GetValue(), shared, g_system_filter.load());
                    if (R_FAILED(rc)) {
                        this->ReturnScanner();
                        g_scanning = false;
                        m_scan_retry_after = now + 1'000;
                    }
                }

                void StopScan() {
                    g_scan_events_until = NowMs() + ScanEventGraceMs;
                    const Result rc = btdrvStopBleScan();
                    this->ReturnScanner();
                    g_scanning = false;
                    log::Write("stop scan: 0x%x, heard %u advertisements, %u from supported controllers", rc.GetValue(), g_advertisements.load(), m_scan_results);
                }

                static Result EnableFilter(bool enable) {
                    ++g_own_filter_events;
                    const Result rc = btdrvEnableBleScanFilter(enable);
                    if (R_FAILED(rc)) {
                        --g_own_filter_events;
                    }
                    return rc;
                }

                /* Puts the scanner back into the state the system believes it's in. */
                void ReturnScanner() {
                    const int filter = g_system_filter;
                    const Result filter_result = filter >= 0 ? EnableFilter(filter != 0) : Result(ResultSuccess());
                    if (g_system_scanning) {
                        const Result rc = btdrvStartBleScan();
                        log::Write("resumed the system's scan: filter=0x%x scan=0x%x", filter_result.GetValue(), rc.GetValue());
                    }
                }

                /* Every controller gets a client of its own if possible, as the system does. */
                static u8 GetSharedClient(size_t slot) {
                    const size_t count = GetSystemClientCount();
                    return count > 0 ? GetBorrowedClient(slot % count) : InvalidClientIf;
                }

                void HandleScanResult(const Event &event) {
                    if (event.op_type == OpTypeScanSample) {
                        log::WriteHex("scan sample (status, device type, address type, count, AD types)", event.data, event.size);
                        return;
                    }

                    const bool pairing = event.data[0] != 0;
                    const bool returning = !pairing && IsRememberingEnabled() && g_host_address_known && IsHostAddress(event.data + 1, g_host_address);
                    if (m_scan_results++ < 5) {
                        log::Write("found %s, %s", GetProductName(event.value), pairing ? "ready to pair" : returning ? "calling this console" : "looking for another console (hold its sync button)");
                    }
                    /* New controllers are only accepted while the console is searching, not whenever we happen to be listening. */
                    const bool accept = returning || (pairing && g_inquiry == Inquiry::Ours);
                    if (!g_scanning || !accept || !CanConnect()) {
                        return;
                    }

                    size_t slot = MaxControllers;
                    for (size_t i = 0; i < MaxControllers; ++i) {
                        if (g_controllers[i].HasAddress(event.address)) {
                            if (g_controllers[i].IsStale(NowMs())) {
                                /* The next advertisement will be used to connect again. */
                                g_controllers[i].Abort("the controller is looking for a console again");
                            }
                            return;
                        }
                        if (slot == MaxControllers && g_controllers[i].IsIdle()) {
                            slot = i;
                        }
                    }
                    if (slot == MaxControllers) {
                        return;
                    }

                    this->StopScan();
                    m_scan_retry_after = NowMs() + 500;

                    const u8 own = g_client_if, borrowed = GetSharedClient(slot);
                    const bool use_borrowed = own == InvalidClientIf || (m_prefer_borrowed && borrowed != InvalidClientIf);
                    const u8 client_if = use_borrowed ? borrowed : own;
                    if (client_if == InvalidClientIf) {
                        log::Write("no GATT client to connect with");
                        return;
                    }

                    if (!g_controllers[slot].Connect(event.address, event.value, pairing, use_borrowed ? ConnectMethod::Borrowed : ConnectMethod::Own, client_if)) {
                        if (!use_borrowed) {
                            /* The registration doesn't survive the radio being turned off, for example by sleep mode. */
                            g_client_if = InvalidClientIf;
                            m_register_attempts = 0;
                        }
                        m_prefer_borrowed = !m_prefer_borrowed;
                    }
                }

                void HandleConnection(const Event &event) {
                    log::Write("connection event: result=0x%x status=%u client_if=%u conn_id=%u reason=0x%x", event.result, event.status, event.client_if, event.conn_id, event.value);

                    if (event.status == 0 && event.result == 0) {
                        for (auto &controller : g_controllers) {
                            if (controller.IsConnecting(event.address) && controller.IsMadeWith(event.client_if)) {
                                controller.OnConnected(event.conn_id);
                                return;
                            }
                        }
                        for (auto &controller : g_controllers) {
                            if (controller.HasAddress(event.address)) {
                                /* The same link, as reported to one of the other clients. */
                                return;
                            }
                        }
                        /* We already gave up on this one. */
                        static_cast<void>(btdrvDisconnectGattServer(event.conn_id));
                        return;
                    }

                    for (auto &controller : g_controllers) {
                        if (controller.IsConnection(event.conn_id) || (controller.IsConnecting(event.address) && controller.IsMadeWith(event.client_if))) {
                            if (controller.IsConnecting(event.address)) {
                                g_connect_failed = true;
                            }
                            controller.OnDisconnected(event.value);
                            return;
                        }
                    }
                }

                void HandleNotify(Controller *controller, const Event &event) {
                    switch (event.op_type) {
                        case BtdrvGattOperationType_Notification:
                        case BtdrvGattOperationType_Indication:
                            if (event.characteristic == Characteristic::Response) {
                                controller->OnResponse(event.data, event.size);
                            }
                            break;
                        case BtdrvGattOperationType_CharacteristicRead:
                            controller->OnCharacteristicRead(event.result, event.data, event.size);
                            break;
                        case BtdrvGattOperationType_DescriptorWrite:
                            controller->OnDescriptorWritten(event.result);
                            break;
                        default:
                            if (event.result != 0) {
                                log::Write("GATT operation %u failed: 0x%x", event.op_type, event.result);
                            }
                            break;
                    }
                }
        };

        constinit Manager g_manager;

        void ThreadFunc(void *) {
            /* btdrv must be up and running before we can use it. */
            mitm::WaitInitialized();
            bluetooth::ble::WaitInitialized();

            log::Write("---- Switch 2 controller support started (test build 14), system version %u.%u.%u ----", hos::GetVersion() >> 24, (hos::GetVersion() >> 16) & 0xff, (hos::GetVersion() >> 8) & 0xff);

            for (size_t i = 0; i < MaxControllers; ++i) {
                g_controllers[i].SetIndex(i);
            }
            g_manager.Start();

            static constinit Event s_event = {};
            for (;;) {
                /* Vibration has to be sent on time. */
                g_wake_event.TimedWait(TimeSpan::FromMilliSeconds(g_vibrating.exchange(false) ? 4 : TickIntervalMs));
                for (auto &controller : g_controllers) {
                    controller.PollInput();
                    controller.UpdateNative();
                    controller.UpdateVibration(NowMs());
                }
                while (g_queue.Pop(&s_event)) {
                    g_manager.HandleEvent(s_event);
                }
                g_manager.Tick();
            }
        }

        Characteristic IdentifyCharacteristic(const BtdrvGattAttributeUuid &uuid) {
            if (UuidEquals(uuid.uuid, uuid.size, InputReport05Uuid)) {
                return Characteristic::Input;
            }
            for (const auto &reference : { ResponseUuid, ExtResponseUuidPro, ExtResponseUuidL, ExtResponseUuidR }) {
                if (UuidEquals(uuid.uuid, uuid.size, reference)) {
                    return Characteristic::Response;
                }
            }
            return Characteristic::Other;
        }

        void Submit(const Event &event) {
            g_queue.Push(event);
            g_wake_event.Signal();
        }

        void StoreInput(u32 conn_id, const u8 *data, size_t size) {
            for (auto &slot : g_inputs) {
                std::scoped_lock lk(slot.lock);
                if (slot.conn_id != conn_id) {
                    continue;
                }
                const s64 now = NowMs();
                if (slot.last_ms != 0) {
                    slot.max_gap_ms = std::max(slot.max_gap_ms, now - slot.last_ms);
                }
                slot.last_ms = now;
                ++slot.received;
                slot.replaced += slot.fresh;
                slot.size  = std::min(size, sizeof(slot.data));
                slot.fresh = true;
                std::memcpy(slot.data, data, slot.size);
                break;
            }
            g_wake_event.Signal();
        }

        /* Records something the system did or was about to be told, without holding up the Bluetooth thread. */
        void Trace(u8 op_type, u32 type, u32 id, u32 value, bool flag) {
            Event event = {};
            event.value   = type;
            event.op_type = op_type;
            event.conn_id = id;
            event.result  = value;
            event.status  = flag;
            event.characteristic = Characteristic::Input;
            Submit(event);
        }

        /* Decides about events for connections that aren't ours. Returns true to keep them from the system. */
        bool Withhold(bluetooth::BleEventType type, u32 conn_id) {
            if (IsSystemConnection(conn_id)) {
                return false;
            }
            Event event = {};
            event.type    = type;
            event.op_type = OpTypeWithheld;
            event.conn_id = conn_id;
            event.characteristic = Characteristic::Input;   /* first to be dropped if the queue fills up */
            Submit(event);
            return true;
        }

    }

    void Launch() {
        if (!mitm::GetGlobalConfig()->switch2.enable || hos::GetVersion() < hos::Version_12_0_0) {
            return;
        }

        /* This is an optional feature, so never take the system down if it can't start. */
        if (R_FAILED(os::CreateThread(&g_thread, ThreadFunc, nullptr, g_thread_stack, ThreadStackSize, ThreadPriority))) {
            return;
        }
        os::SetThreadNamePointer(&g_thread, "mc::Switch2Thread");
        os::StartThread(&g_thread);
        log::Launch();
        g_launched = true;
    }

    void NotifyInquiryStatus(bool started) {
        if (!g_launched) {
            return;
        }
        /* Only real events come through here, not the ones we make up during our own turn. */
        if (started) {
            g_inquiry_started = NowMs();
            g_inquiry = Inquiry::System;
        } else if (g_inquiry == Inquiry::System) {
            g_inquiry_ended = NowMs();
            g_inquiry = Inquiry::None;
        }
        Trace(OpTypeInquiry, 0, 0, 0, started);
    }

    bool AbsorbStartInquiry(u32 services, s64 duration) {
        if (!g_launched) {
            return false;
        }
        const s64 now = NowMs();
        if (now >= g_inquiry_ended + TurnResetMs) {
            /* The user just opened the pairing screen. */
            g_next_turn_ours = true;
        }

        /* Said before looking at the scanner, just as our own thread claims the scanner before looking at this. */
        g_inquiry_started = now;
        g_turn_cancelled  = false;
        g_inquiry         = Inquiry::System;
        const bool ours = g_ble_enabled && g_awake && (g_next_turn_ours || g_scanning);
        g_next_turn_ours = !ours;
        if (ours) {
            g_inquiry = Inquiry::Ours;
            bluetooth::core::InjectInquiryStatus(true, services);
        }
        Trace(OpTypeSystemCall, 8, 0, static_cast<u32>(duration / 1'000'000), ours);
        return ours;
    }

    void NotifyStartInquiryResult(Result result) {
        if (g_launched && R_FAILED(result)) {
            g_inquiry = Inquiry::None;
            Trace(OpTypeSystemCall, 8, 0, result.GetValue(), false);
        }
    }

    bool AbsorbStopInquiry() {
        if (!g_launched) {
            return false;
        }
        const bool ours = g_inquiry == Inquiry::Ours;
        g_turn_cancelled = ours;
        Trace(OpTypeSystemCall, 9, 0, 0, ours);
        return ours;
    }

    bool HandleBleEvent(bluetooth::BleEventType type, const bluetooth::BleEventInfo *info) {
        /* The system's clients are registered during boot, possibly before our own thread is up. */
        if (!g_launched) {
            if (type == BtdrvBleEventType_ClientRegistration && info->client_registration.result == 0) {
                UpdateSystemClients(info->client_registration.client_if, info->client_registration.status != 0);
            }
            return false;
        }

        Event event = {};
        event.type = type;

        switch (type) {
            case BtdrvBleEventType_ClientRegistration:
                if (!g_registering.exchange(false)) {
                    /* Not ours, so it's one of the system's. */
                    if (info->client_registration.result == 0) {
                        UpdateSystemClients(info->client_registration.client_if, info->client_registration.status != 0);
                    }
                    return false;
                }
                event.result    = info->client_registration.result;
                event.status    = info->client_registration.status;
                event.client_if = info->client_registration.client_if;
                if (event.result == 0) {
                    g_client_if = event.client_if;
                }
                break;

            case BtdrvBleEventType_ScanResult: {
                if (!g_scanning) {
                    /* The system only gets these if it's scanning itself. */
                    return g_used_scanner && (!g_system_scanning || (info->scan_result.status != 2 && NowMs() < g_scan_events_until));
                }
                ++g_advertisements;
                const auto &scan = info->scan_result;
                bool found = false;
                for (size_t i = 0; i < std::min<size_t>(scan.count, util::size(scan.ad_list)) && !found; ++i) {
                    bool pairing = false;
                    if (scan.ad_list[i].type == 0xff && ParseManufacturerData(scan.ad_list[i].data, sizeof(scan.ad_list[i].data), &event.value, &pairing, event.data + 1)) {
                        event.address = scan.address;
                        event.data[0] = pairing;
                        found = true;
                    }
                }
                if (!found) {
                    /* Record the shape of the first few, without anything that identifies other people's devices. */
                    if (g_scan_samples++ < 3) {
                        event.op_type = OpTypeScanSample;
                        event.data[event.size++] = scan.status;
                        event.data[event.size++] = scan.device_type;
                        event.data[event.size++] = scan.ble_addr_type;
                        event.data[event.size++] = scan.count;
                        for (size_t i = 0; i < util::size(scan.ad_list); ++i) {
                            event.data[event.size++] = scan.ad_list[i].type;
                        }
                        Submit(event);
                    }
                    return true;
                }
                break;
            }

            case BtdrvBleEventType_ScanFilter:
                /* Every time we switch filtering on or off gives one of these, anything else is an answer to the system. */
                if ((info->scan_filter.action == BtdrvBleScanFilterAction_Enable || info->scan_filter.action == BtdrvBleScanFilterAction_Disable) && g_own_filter_events > 0) {
                    --g_own_filter_events;
                    return true;
                }
                return false;

            case BtdrvBleEventType_ClientConnection:
                if (!IsOurConnection(info->client_connection.conn_id) && !IsOurAddress(info->client_connection.address) && (g_client_if == InvalidClientIf || info->client_connection.client_if != g_client_if)) {
                    const bool connected = info->client_connection.result == 0 && info->client_connection.status == 0;
                    /* A disconnect for something the system never connected to is about one of ours, even if the address is missing. */
                    if (g_isolated && !connected && !IsSystemConnection(info->client_connection.conn_id)) {
                        return Withhold(type, info->client_connection.conn_id);
                    }
                    UpdateSystemConnections(info->client_connection.conn_id, connected);
                    return false;
                }
                event.result  = info->client_connection.result;
                event.status  = info->client_connection.status;
                event.conn_id = info->client_connection.conn_id;
                event.address = info->client_connection.address;
                event.value   = info->client_connection.reason;
                event.client_if = info->client_connection.client_if;
                if (event.result == 0 && event.status == 0 && !IsOurConnection(event.conn_id) && g_pending_conn_id == InvalidConnId) {
                    g_pending_conn_id = event.conn_id;
                }
                break;

            case BtdrvBleEventType_ConnectionUpdate:
                if (!IsOurConnection(info->connection_update.conn_id)) {
                    return Withhold(type, info->connection_update.conn_id);
                }
                event.result  = info->connection_update.result;
                event.conn_id = info->connection_update.conn_id;
                event.value   = info->connection_update.conn_interval;
                break;

            case BtdrvBleEventType_PreferredConnectionParameters:
                if (!IsOurConnection(info->preferred_connection_parameters.conn_id)) {
                    return Withhold(type, info->preferred_connection_parameters.conn_id);
                }
                event.conn_id = info->preferred_connection_parameters.conn_id;
                event.value   = info->preferred_connection_parameters.max_conn_interval;
                break;

            case BtdrvBleEventType_ClientNotify: {
                const auto &notify = info->client_notify;
                if (!IsOurConnection(notify.conn_id)) {
                    return Withhold(type, notify.conn_id);
                }
                if (notify.op_type == BtdrvGattOperationType_Notification && IdentifyCharacteristic(notify.char_uuid) == Characteristic::Input) {
                    StoreInput(notify.conn_id, notify.data, notify.size);
                    return true;
                }
                event.result         = notify.result;
                event.conn_id        = notify.conn_id;
                event.op_type        = notify.op_type;
                event.characteristic = IdentifyCharacteristic(notify.char_uuid);
                event.size           = std::min<size_t>(notify.size, sizeof(event.data));
                std::memcpy(event.data, notify.data, event.size);
                /* Descriptor writes on the input characteristic aren't input, so they mustn't be dropped as such. */
                if (notify.op_type != BtdrvGattOperationType_Notification && event.characteristic == Characteristic::Input) {
                    event.characteristic = Characteristic::Other;
                }
                break;
            }

            case BtdrvBleEventType_ClientCacheSave:
                if (!IsOurConnection(info->client_cache_save.conn_id)) {
                    return Withhold(type, info->client_cache_save.conn_id);
                }
                event.result  = info->client_cache_save.result;
                event.conn_id = info->client_cache_save.conn_id;
                event.value   = info->client_cache_save.count;
                break;

            case BtdrvBleEventType_ClientCacheLoad:
                if (!IsOurConnection(info->client_cache_load.conn_id)) {
                    return Withhold(type, info->client_cache_load.conn_id);
                }
                event.result  = info->client_cache_load.result;
                event.conn_id = info->client_cache_load.conn_id;
                break;

            case BtdrvBleEventType_ClientConfigureMtu:
                if (!IsOurConnection(info->client_configure_mtu.conn_id)) {
                    return Withhold(type, info->client_configure_mtu.conn_id);
                }
                event.result  = info->client_configure_mtu.result;
                event.conn_id = info->client_configure_mtu.conn_id;
                event.value   = info->client_configure_mtu.mtu;
                break;

            default:
                return g_isolated ? Withhold(type, 0) : false;
        }

        Submit(event);
        return true;
    }

    void SetVibration(u32 handle, float low, float low_hz, float high, float high_hz) {
        const u32 style = handle & 0xff, player = (handle >> 8) & 0xff;
        u32 motor = (handle >> 16) & 0xff;
        /* A single Joy-Con has just the one. */
        constexpr u32 StyleLeft = 6, StyleRight = 7;
        motor = style == StyleLeft ? 0 : style == StyleRight ? 1 : motor;
        if (!g_launched || player >= MaxPlayers || motor > 1) {
            return;
        }
        const Vibration value = MakeVibration(low, low_hz, high, high_hz);
        {
            std::scoped_lock lk(g_vibration_lock);
            g_vibration[player][motor].Push(value, NowMs());
        }
        RecordVibration(motor, value);
    }

    void RecordVibration(u32 motor, const Vibration &value) {
        std::scoped_lock lk(g_vibration_lock);
        const s64 now = NowMs();
        g_vibration_strongest_low  = std::max<u32>(g_vibration_strongest_low, value.low);
        g_vibration_strongest_high = std::max<u32>(g_vibration_strongest_high, value.high);

        if (g_trace_count == 0 && g_traces < MaxTraces && value.low > 0xffff / 20) {
            g_trace_started = now;
        }
        if (g_trace_count > 0 ? g_trace_count < util::size(g_trace) : g_trace_started == now) {
            g_trace[g_trace_count++] = { static_cast<u16>(std::min<s64>(now - g_trace_started, 0xffff)), static_cast<u8>(motor), value };
        }
        ++g_vibration_calls;
    }

    bool IsNativeModeEnabled() {
        const auto *config = mitm::GetGlobalConfig();
        return config->switch2.enable && config->switch2.native_pro_controller && hos::GetVersion() >= hos::Version_13_0_0;
    }

    void RequestDisconnect(const bluetooth::Address &address) {
        for (size_t i = 0; i < MaxControllers; ++i) {
            if (g_addresses[i] == PackAddress(address)) {
                log::Write("[%zu] the system wants to disconnect it", i);
                g_disconnect_requests[i] = true;
                g_wake_event.Signal();
            }
        }
    }

    void NotifyVibration() {
        g_wake_event.Signal();
    }

    bool IsMotionWanted() {
        return IsMotionEnabled() && (g_known.count > 0 || CountLinks() > 0);
    }

    void StopVibration() {
        std::scoped_lock lk(g_vibration_lock);
        const s64 now = NowMs();
        for (auto &player : g_vibration) {
            for (auto &queue : player) {
                queue.Push({}, now);
            }
        }
    }

    void NotifyPowerState(bool awake) {
        if (!g_launched || g_awake.exchange(awake) == awake) {
            return;
        }
        g_sleep_ready_event.Clear();
        g_wake_event.Signal();
        if (!awake) {
            /* The system expects a prompt answer, so don't insist. */
            g_sleep_ready_event.TimedWait(TimeSpan::FromMilliSeconds(500));
        }
    }

    void NotifyUnreadEvent(bluetooth::BleEventType type) {
        if (g_launched) {
            Trace(OpTypeUnread, type, 0, 0, false);
        }
    }

    bool HandleCoreEvent(bluetooth::EventType type, const bluetooth::EventInfo *info) {
        if (!g_launched || !g_isolated || hos::GetVersion() < hos::Version_12_0_0 || type == BtdrvEventType_InquiryDevice) {
            return false;
        }

        bool ours = false;
        u32 detail = 0;
        std::memcpy(&detail, info, sizeof(detail));
        switch (type) {
            case BtdrvEventType_Connection:             ours = IsOurAddress(info->connection.v12.addr); break;
            case BtdrvEventType_Tsi:                    ours = IsOurAddress(info->tsi.addr); detail = info->tsi.status; break;
            case BtdrvEventType_BurstMode:              ours = IsOurAddress(info->burst_mode.addr); detail = info->burst_mode.status; break;
            case BtdrvEventType_SetZeroRetransmission:  ours = IsOurAddress(info->set_zero_retransmission.addr); detail = info->set_zero_retransmission.status; break;
            case BtdrvEventType_MoveToSecondaryPiconet: ours = IsOurAddress(info->move_to_secondary_piconet.addr); detail = info->move_to_secondary_piconet.status; break;
            case BtdrvEventType_PairingPinCodeRequest:
            case BtdrvEventType_SspRequest:             detail = 0; break;
            default: break;
        }
        Trace(OpTypeCoreEvent, type, 0, detail, ours);
        return ours;
    }

    bool HandleHidEvent(bluetooth::HidEventType type, const bluetooth::HidEventInfo *info) {
        if (!g_launched || !g_isolated || hos::GetVersion() < hos::Version_12_0_0 || type != BtdrvHidEventType_Connection) {
            return false;
        }
        const bool ours = IsOurAddress(info->connection.v12.addr);
        Trace(OpTypeHidEvent, type, 0, info->connection.v12.status, ours);
        return ours;
    }

    namespace {

        constexpr bool IsScanCommand(u32 command) {
            return (command >= 55 && command <= 61) || command == 98;
        }

        void NoteSystemCall(u32 command, bool flag) {
            switch (command) {
                case 47: g_ble_enabled = true;                  break;  /* EnableBle */
                case 3:                                                 /* DisableBluetooth */
                case 48:                                                /* DisableBle, which ends scans and connections */
                    g_system_scanning = false;
                    g_scanning        = false;
                    g_ble_enabled     = false;
                    g_ble_lost        = true;
                    if (g_inquiry == Inquiry::Ours) {
                        g_turn_cancelled = true;    /* the system still expects to be told */
                    } else {
                        g_inquiry = Inquiry::None;
                    }
                    g_wake_event.Signal();
                    break;
                case 55: g_system_scanning = true;              break;
                case 56: g_system_scanning = false;             break;
                case 61: g_system_filter   = flag ? 1 : 0;      break;
                default: break;
            }
        }

    }

    bool AbsorbSystemCall(u32 command, bool flag) {
        if (!g_launched) {
            return false;
        }
        g_last_system_call = NowMs();

        /* While we're scanning, the system's scan is put off until we're done. Changes to its list of filters can go ahead. */
        if (!g_scanning || (command != 55 && command != 56 && command != 61)) {
            return false;
        }
        NoteSystemCall(command, flag);
        Trace(OpTypeSystemCall, command, 0, 0, true);
        return true;
    }

    Result HandleSystemCall(u32 command, bool flag, Result result) {
        g_last_system_call = NowMs();
        /* btm treats a failed scan request as fatal. Once we've used the scanner, a failure may well be our doing. */
        const bool mask = R_FAILED(result) && g_used_scanner && IsScanCommand(command);
        if (R_SUCCEEDED(result) || mask) {
            NoteSystemCall(command, flag);
        }
        if (g_launched) {
            Trace(OpTypeSystemCall, command, 0, result.GetValue(), mask);
        }
        if (mask) {
            return ResultSuccess();
        }
        return result;
    }


}
