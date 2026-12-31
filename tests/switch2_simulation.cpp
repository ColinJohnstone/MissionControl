/* Runs the real connection manager against a simulated controller that gives the replies recorded from real hardware. */
#include "shim/stratosphere.hpp"
#define STRATOSPHERE_SHIM 1
/* Stand-ins for the project headers the manager includes. */
namespace ams::bluetooth { using Address = ::BtdrvAddress; using BleEventType = ::BtdrvBleEventType; using BleEventInfo = ::BtdrvBleEventInfo; using EventType = ::BtdrvEventType; using EventInfo = ::BtdrvEventInfo; using HidEventType = ::BtdrvHidEventType; using HidEventInfo = ::BtdrvHidEventInfo; namespace ble { inline void WaitInitialized() { } } namespace core { void InjectInquiryStatus(bool started, u32 services); } }
#include "switch2_motion.hpp"
#include "switch2_vibration.hpp"
struct MotionSeen { size_t player = 99; int sensor = -1; unsigned count = 0; ams::switch2::motion::Sample last = {}; };
namespace ams::mitm::hid { enum Sensor { FullKey, JoyLeft, JoyRight }; } inline MotionSeen g_motion;
namespace ams::mitm::hid::shared_memory { inline void AddMotion(size_t p, Sensor s, const switch2::motion::Sample &m) { g_motion.player = p; g_motion.sensor = s; g_motion.last = m; ++g_motion.count; } inline void LogMotion() { } }
namespace ams::mitm { struct Config { struct { bool enable_rumble = true, enable_motion = true; } general; struct { bool enable = true, enable_log = true, remember = true, native_pro_controller = false; } switch2; }; inline Config g_config; inline Config *GetGlobalConfig() { return &g_config; } inline void WaitInitialized() { } }
namespace ams::utils { inline bool BluetoothAddressCompare(BtdrvAddress a, BtdrvAddress b) { return !std::memcmp(&a, &b, sizeof(a)); } }
#include "switch2_protocol.hpp"
/* The driver itself has its own test. Here it's about when the system gets to see it. */
struct Native { bool available = true, fails = false; int added = 0, removed = 0, updates = 0; bool listed = false; u8 lights = 0; ams::switch2::protocol::InputReport last = {}; ams::switch2::vibration::Queue motors[2]; }; inline Native g_native;
namespace ams::mitm::btm::condition { inline bool IsAvailable() { return g_native.available; } }
namespace ams::controller {
    struct Switch2ProController { ams::bluetooth::Address address; os::SdkMutex lock; Switch2ProController(ams::bluetooth::Address a, const switch2::protocol::StickCalibration &, const switch2::protocol::StickCalibration &) : address(a) { } void Update(const switch2::protocol::InputReport &r) { if (!g_native.listed) __builtin_trap(); g_native.last = r; ++g_native.updates; } os::SdkMutex &GetVibrationLock() { return lock; } switch2::vibration::Queue *GetMotors() { return g_native.motors; } u8 GetLights() const { return g_native.lights; } };
    inline Result AttachVirtualHandler(std::shared_ptr<Switch2ProController>) { if (g_native.listed) __builtin_trap(); if (g_native.fails) return 0x202; g_native.listed = true; ++g_native.added; return 0; }
    inline void RemoveVirtualHandler(ams::bluetooth::Address a) { if (!g_native.listed || a.address[0] != 0x98) __builtin_trap(); g_native.listed = false; ++g_native.removed; }
}
#include "manager_header.inc"
#include "switch2_storage.hpp"
namespace ams::switch2::storage { static KnownControllers g_file = {}; static int g_saves = 0; void Load(KnownControllers *o) { *o = g_file; } bool Save(const KnownControllers &k) { g_file = k; ++g_saves; return true; } }
namespace ams::switch2::log { inline void Launch() { } void Write(const char *, ...); void WriteHex(const char *, const void *, size_t); }
#include "manager_under_test.inc"
#include <cstdlib>
#include <deque>
#include <functional>

using namespace ams;
static int g_failures = 0; static bool g_verbose = false; static std::string g_log;
#define CHECK(x) do { if (!(x)) { std::printf("  FAIL line %d: %s\n", __LINE__, #x); ++g_failures; } } while (0)
namespace ams::switch2::log {
    void Write(const char *f, ...) { char b[512]; va_list a; va_start(a, f); std::vsnprintf(b, sizeof b, f, a); va_end(a); g_log += b; g_log += '\n'; if (g_verbose) std::printf("  [%6lld] %s\n", sim::now_ms, b); }
    void WriteHex(const char *l, const void *, size_t n) { Write("%s (%zu bytes)", l, n); }
}
static std::vector<u8> Hex(const std::string &s) { std::vector<u8> v; for (size_t i = 0; i + 1 < s.size(); i += 2) v.push_back(std::strtoul(s.substr(i, 2).c_str(), nullptr, 16)); return v; }

struct Sim {
    /* scenario */
    u16 pid = 0x2069; bool big_endian = false, padded = true, silent_responses = false, no_service_until_asked = false, never_connect = false, reconnect_adv = false; int lose_every = 0; int reports_until_drop = -1; bool refuse_register = false, only_filtered = false, only_managed = false, connect_fails = false; int system_clients = 0; bool other_clients = false, late_events = false, system_device = false, no_address = false, system_scans = false, unknown_scan = false, silent_drop = false; int calls = 0, expect_states = 0; std::string pairing; bool call_us = false, never_advertise = false; int vib = 0, vib_loud = 0, attaches = 0; long long vib_last = 0; u8 vib_data[42] = {}, features = 0, lights = 0, sample = 0, indicator = 0x3; bool drop_device = false; s16 accel[3] = { 0, 0, 4096 }, gyro[3] = { 12, -20, 5 };
    /* state */
    std::deque<std::pair<long long, BtdrvBleEventInfo>> events; std::deque<BtdrvBleEventType> types;
    bool scanning = false, connected = false, input_on = false, resp_on = false, asked = false; long long connected_at = 0; int commands = 0, forwarded = 0, registrations = 0, disconnects = 0, connects = 0;
    u8 client = 3; bool filtered = false, managed_scan = false, managed = false; bool attached = false; HiddbgHdlsDeviceInfo device{}; HiddbgHdlsState state{}; int states = 0; u32 buttons = 0; u16 stick[4] = { 0x7b3, 0x836, 0x82c, 0x840 }; u32 counter = 0; long long end = 40'000; std::function<void()> on_step;
} g;

static void Push(BtdrvBleEventType t, const BtdrvBleEventInfo &i, int delay = 5) { g.events.emplace_back(sim::now_ms + delay, i); g.types.push_back(t); }
/* The system's Bluetooth manager aborts (2143-0272) when it's told about a connection it doesn't know, so model that strictly. */
static int g_btm_aborts = 0; static std::vector<u32> g_btm_conns;
static void Btm(BtdrvBleEventType t, const BtdrvBleEventInfo &e) {
    u32 id = 0; const char *what = nullptr;
    switch (t) {
        case BtdrvBleEventType_ClientConnection: if (!g.managed && e.client_connection.address.address[0] == 0x98) { what = "connection"; break; } if (e.client_connection.status == 0) { g_btm_conns.push_back(e.client_connection.conn_id); return; } id = e.client_connection.conn_id; what = "disconnect"; break;
        case BtdrvBleEventType_ConnectionUpdate: id = e.connection_update.conn_id; what = "connection update"; break;
        case BtdrvBleEventType_ClientConfigureMtu: id = e.client_configure_mtu.conn_id; what = "mtu"; break;
        case BtdrvBleEventType_ClientNotify: id = e.client_notify.conn_id; what = "notification"; break;
        case BtdrvBleEventType_ClientCacheSave: id = e.client_cache_save.conn_id; what = "cache"; break;
        default: return;
    }
    if (what && std::find(g_btm_conns.begin(), g_btm_conns.end(), id) == g_btm_conns.end()) { if (g_btm_aborts++ < 3) std::printf("  btm ABORT 2143-0272: %s for unknown connection %u\n", what, id); }
}
/* The pairing screen, which has btm search for as long as it's open. A search never ends if the scanner is touched meanwhile, and btm restarts Bluetooth after 22 seconds of that. */
static struct { bool open = false, real = false, absorbed = false, broken = false; long long started = 0; int real_done = 0, turns = 0, restarts = 0; } g_inq;
static void CloseScreen();
/* The one scanner in the system: starting it twice, stopping it twice or removing a filter that isn't there are errors. */
static struct { bool on = false, filter = false; int conditions = 0; } g_scanner;
static ::Result ScannerCommand(u32 command, bool flag) {
    if (g_inq.real && (command == 55 || command == 56)) g_inq.broken = true;
    switch (command) {
        case 55: if (g_scanner.on) return 0x2a871; g_scanner.on = true; return 0;
        case 56: if (!g_scanner.on) return 0x2a871; g_scanner.on = false; return 0;
        case 57: ++g_scanner.conditions; return 0;
        case 58: if (g_scanner.conditions == 0) return 0x2a871; --g_scanner.conditions; return 0;
        case 60: g_scanner.conditions = 0; return 0;
        case 61: g_scanner.filter = flag; return 0;
        default: return 0;
    }
}
static bool g_btm_scan = false; static int g_ble_offs = 0; static bool g_ble_off = false; extern "C" ::Result btdrvDisableBle(void);
/* A scan request made by btm, taking the same route as in the service. A failure is fatal to it. */
static void BtmCall(u32 command, bool flag = false) {
    ::Result rc;
#ifdef OLD_API
    rc = switch2::HandleSystemCall(command, ScannerCommand(command, flag)).GetValue();
#else
    rc = switch2::AbsorbSystemCall(command, flag) ? 0 : switch2::HandleSystemCall(command, flag, command == 48 ? btdrvDisableBle() : ScannerCommand(command, flag)).GetValue();
#endif
    if (command == 48) { g_ble_off = true; g_inq.real = false; } if (command == 47) g_ble_off = false;
    if (command == 55) g_btm_scan = true; if (command == 56) g_btm_scan = false;
    if (rc && g_btm_aborts++ < 3) std::printf("  btm ABORT 2143-0272: scan command %u failed (0x%x) at %lldms\n", command, rc, sim::now_ms);
}
static void Clients(bool on) { for (int i = 1; i <= g.system_clients; ++i) { BtdrvBleEventInfo e{}; e.client_registration.client_if = i; e.client_registration.status = on; CHECK(!switch2::HandleBleEvent(BtdrvBleEventType_ClientRegistration, &e)); } }
void bluetooth::core::InjectInquiryStatus(bool started, u32) { if (!started) { CHECK(g_inq.absorbed); g_inq.absorbed = false; ++g_inq.turns; } }
static void InquiryStep() {
    if (g_inq.real && !g_inq.broken && sim::now_ms >= g_inq.started + 10'970) { g_inq.real = false; ++g_inq.real_done; switch2::NotifyInquiryStatus(false); }
    if ((g_inq.real || g_inq.absorbed) && sim::now_ms >= g_inq.started + 21'900) { ++g_inq.restarts; std::printf("  btm RESTARTS Bluetooth at %lldms, search never ended\n", sim::now_ms); g_inq.real = g_inq.absorbed = false; BtmCall(48); Clients(false); Clients(true); BtmCall(47); }
    if (g_inq.open && !g_ble_off && !g_inq.real && !g_inq.absorbed) {
        g_inq.started = sim::now_ms; g_inq.broken = false; g_inq.absorbed = true;
        if (!switch2::AbsorbStartInquiry(0xffffffff, 10'240'000'000)) { g_inq.absorbed = false; g_inq.real = true; g_inq.broken = g_scanner.on; switch2::NotifyStartInquiryResult(0); switch2::NotifyInquiryStatus(true); }
    }
}
static void CloseScreen() { if (!g_inq.open) return; g_inq.open = false; if (g_inq.absorbed) CHECK(switch2::AbsorbStopInquiry()); else if (g_inq.real) { CHECK(!switch2::AbsorbStopInquiry()); g_inq.real = false; switch2::NotifyInquiryStatus(false); } }
static BtdrvGattAttributeUuid U(const switch2::protocol::Uuid128 &u) { BtdrvGattAttributeUuid o{}; o.size = 16; for (int i = 0; i < 16; ++i) o.uuid[i] = g.big_endian ? u.b[i] : u.b[15 - i]; return o; }
static bool Same(const BtdrvGattAttributeUuid &a, const BtdrvGattAttributeUuid &b) { return a.size == b.size && !std::memcmp(a.uuid, b.uuid, a.size); }
struct Done { }; 
void sim::Step() {
    now_ms += 15; if (now_ms > g.end) throw Done{};
    if (g.on_step) g.on_step();
    InquiryStep();
    if (g.system_scans && now_ms >= 9000 && (now_ms - 900) % 6000 == 300) { if (g_btm_scan) { BtmCall(56); BtmCall(58); } BtmCall(57); BtmCall(61, true); BtmCall(55); }
    if (g.scanning != g_scanner.on) g.scanning = g_scanner.on;
    if (g.scanning && now_ms % 90 == 0 && !(g_scanner.filter && g_scanner.conditions)) {
        BtdrvBleEventInfo i{}; i.scan_result.status = 2; i.scan_result.address = { { 0x98, 0xe2, 0x55, 1, 2, 3 } }; i.scan_result.count = 2; i.scan_result.ad_list[0].type = 1; i.scan_result.ad_list[0].data[0] = 6;
        auto d = Hex(g.call_us ? "53050100037e0569200001005544332211980f00000000000000" : g.reconnect_adv ? "53050100037e0569200001005f1185ebf1480f00000000000000" : "53050100037e0569200001000000000000000f00000000000000"); d[7] = g.pid & 0xff; i.scan_result.ad_list[1].type = 0xff; i.scan_result.ad_list[1].size = d.size(); std::memcpy(i.scan_result.ad_list[1].data, d.data(), d.size());
        if (!g.never_advertise) Push(BtdrvBleEventType_ScanResult, i, 0);
        BtdrvBleEventInfo other{}; other.scan_result.status = 2; other.scan_result.count = 1; other.scan_result.ad_list[0].type = 0xff; other.scan_result.ad_list[0].data[0] = 0x4c; Push(BtdrvBleEventType_ScanResult, other, 0);
    }
    if (g.connected && g.input_on) {
        BtdrvBleEventInfo i{}; auto &n = i.client_notify; n.conn_id = 7; n.op_type = BtdrvGattOperationType_Notification; n.char_uuid = U(switch2::protocol::InputReport05Uuid); n.size = 63; ++g.counter; std::memcpy(n.data, &g.counter, 4); std::memcpy(n.data + 4, &g.buttons, 4);
        auto pack = [&](int o, u16 x, u16 y) { n.data[o] = x; n.data[o + 1] = (x >> 8) | (y << 4); n.data[o + 2] = y >> 4; }; pack(0xa, g.stick[0], g.stick[1]); pack(0xd, g.stick[2], g.stick[3]); n.data[0x1f] = 0x00; n.data[0x20] = 0x0f; if (g.features & 4) { std::memcpy(n.data + 0x30, g.accel, 6); std::memcpy(n.data + 0x36, g.gyro, 6); } Push(BtdrvBleEventType_ClientNotify, i, 0);
        if (g.reports_until_drop > 0 && --g.reports_until_drop == 0 && g.silent_drop) { g.connected = g.input_on = false; } else if (g.reports_until_drop == 0 && !g.silent_drop && g.connected) { g.reports_until_drop = -1; g.connected = g.input_on = false; BtdrvBleEventInfo d{}; d.client_connection.status = 2; d.client_connection.client_if = g.client; d.client_connection.conn_id = 7; d.client_connection.address = { { 0x98, 0xe2, 0x55, 1, 2, 3 } }; d.client_connection.reason = 8; Push(BtdrvBleEventType_ClientConnection, d, 0); if (g.no_address) { BtdrvBleEventInfo x = d; x.client_connection.client_if = 1; x.client_connection.conn_id = 0x101; x.client_connection.address = {}; Push(BtdrvBleEventType_ClientConnection, x, 1); } if (g.late_events) { BtdrvBleEventInfo l{}; l.client_notify.conn_id = 7; l.client_notify.char_uuid = U(switch2::protocol::InputReport05Uuid); l.client_notify.op_type = BtdrvGattOperationType_Notification; l.client_notify.size = 63; Push(BtdrvBleEventType_ClientNotify, l, 60); BtdrvBleEventInfo u{}; u.connection_update.conn_id = 7; Push(BtdrvBleEventType_ConnectionUpdate, u, 61); } }
    }
    for (size_t k = 0; k < g.events.size();) { if (g.events[k].first <= now_ms) { auto e = g.events[k].second; auto t = g.types[k]; g.events.erase(g.events.begin() + k); g.types.erase(g.types.begin() + k); if (!switch2::HandleBleEvent(t, &e)) { ++g.forwarded; Btm(t, e); } } else ++k; }
}
extern "C" {
::Result btdrvSetBleConnectionParameter(BtdrvAddress, const BtdrvBleConnectionParameter *, bool) { return 0; }
::Result btdrvConnectGattServer(u8 c, BtdrvAddress a, bool, u64) { ++g.connects; CHECK(c != 0xff && (g.refuse_register ? c <= g.system_clients : c == 3)); if (g.connect_fails) return 0x29e71; if (g.never_connect) return 0; g.client = c; g.connected = true; g.asked = false; g.connected_at = sim::now_ms; BtdrvBleEventInfo i{}; i.client_connection.client_if = c; i.client_connection.conn_id = 7; i.client_connection.address = a; Push(BtdrvBleEventType_ClientConnection, i, 200); BtdrvBleEventInfo s{}; s.client_cache_save.conn_id = 7; s.client_cache_save.count = 10; Push(BtdrvBleEventType_ClientCacheSave, s, 201);
    if (g.other_clients) { /* the stack reports a link to every registered client, each with its own connection id */
        BtdrvBleEventInfo o = i; o.client_connection.client_if = 1; o.client_connection.conn_id = 0x101; Push(BtdrvBleEventType_ClientConnection, o, 210);
        BtdrvBleEventInfo u{}; u.connection_update.conn_id = 0x101; u.connection_update.conn_interval = 12; Push(BtdrvBleEventType_ConnectionUpdate, u, 6000);
        BtdrvBleEventInfo m{}; m.client_configure_mtu.conn_id = 0x101; m.client_configure_mtu.mtu = 512; Push(BtdrvBleEventType_ClientConfigureMtu, m, 400); }
    if (g.system_device) { BtdrvBleEventInfo o{}; o.client_connection.client_if = 1; o.client_connection.conn_id = 0x55; o.client_connection.address = { { 0x11, 2, 3, 4, 5, 6 } }; Push(BtdrvBleEventType_ClientConnection, o, 3000); BtdrvBleEventInfo u{}; u.connection_update.conn_id = 0x55; Push(BtdrvBleEventType_ConnectionUpdate, u, 3500); }
    return 0; }
::Result btdrvDisconnectGattServer(u32) { ++g.disconnects; g.connected = g.input_on = false; return 0; }
::Result btdrvCancelConnectGattServer(u8, BtdrvAddress, bool) { return 0; }
::Result btdrvConfigureAttMtu(u32, u16 m) { BtdrvBleEventInfo i{}; i.client_configure_mtu.conn_id = 7; i.client_configure_mtu.mtu = m; Push(BtdrvBleEventType_ClientConfigureMtu, i, 40); return 0; }
::Result btdrvRegisterGattManagedDataPath(const BtdrvGattAttributeUuid *) { return 0; }
::Result btdrvRegisterGattClient(const BtdrvGattAttributeUuid *) { ++g.registrations; if (g.refuse_register) return 0x29e71; BtdrvBleEventInfo i{}; i.client_registration.client_if = 3; i.client_registration.status = 1; Push(BtdrvBleEventType_ClientRegistration, i, 20); return 0; }
::Result btdrvUnregisterGattClient(u8) { return 0; }
::Result btdrvEnableBleScanFilter(bool f) { BtdrvBleEventInfo i{}; i.scan_filter.action = f ? BtdrvBleScanFilterAction_Enable : BtdrvBleScanFilterAction_Disable; Push(BtdrvBleEventType_ScanFilter, i, 5); return ScannerCommand(61, f); }
::Result btdrvGetAdapterProperty(BtdrvAdapterPropertyType, BtdrvAdapterProperty *p) { const u8 a[] = { 0x98, 0x11, 0x22, 0x33, 0x44, 0x55 }; std::memcpy(p->data, a, 6); return 0; }
::Result btdrvDisableBle(void) { g_scanner.on = false; g.connected = g.input_on = false; ++g_ble_offs; return 0; }
::Result btdrvEnableBle(void) { return 0; } ::Result btdrvClearBleScanFilters(void) { return ScannerCommand(60, false); }
::Result btdrvAddBleScanFilterCondition(const BtdrvBleAdvertiseFilter *f) { return 0; }
static int g_btm_sessions = 0; ::Result btmInitialize(void) { ++g_btm_sessions; CHECK(g_btm_sessions == 1); return 0; } void btmExit(void) { --g_btm_sessions; }
::Result btmBleGetGattClientConditionList(BtmGattClientConditionList *) { return 0; }
::Result btmStartBleScanForGeneral(BtdrvBleAdvertisePacketParameter p) { CHECK(p.company_id == 0x0553); return ScannerCommand(55, false); }
::Result btmStopBleScanForGeneral(void) { return ScannerCommand(56, false); }
::Result btmBleConnect(BtdrvAddress a) { CHECK(g_btm_sessions == 1); const bool f = g.connect_fails, r = g.refuse_register; g.connect_fails = g.refuse_register = false; g.managed = true; const auto rc = btdrvConnectGattServer(3, a, true, 0); g.connect_fails = f; g.refuse_register = r; return rc; }
::Result btdrvStartBleScan(void) { return ScannerCommand(55, false); }
::Result btdrvStopBleScan(void) { return ScannerCommand(56, false); }
::Result btdrvGetGattService(u32, const BtdrvGattAttributeUuid *) { g.asked = true; return 0; }
::Result btdrvGetGattAttribute(BtdrvAddress, u32) { return 0; }
::Result btdrvGetGattFirstCharacteristic(u32, const BtdrvGattId *s, bool, const BtdrvGattAttributeUuid *f, u8 *p, BtdrvGattId *o) { if (sim::now_ms < g.connected_at + 800 || (g.no_service_until_asked && !g.asked)) return 0x271; if (!Same(s->uuid, U(switch2::protocol::ServiceUuid)) || !Same(*f, U(switch2::protocol::InputReport05Uuid))) return 0x271; *p = 0x12; o->uuid = *f; return 0; }
::Result btdrvRegisterGattNotification(u32, bool, const BtdrvGattId *s, const BtdrvGattId *) { CHECK(Same(s->uuid, U(switch2::protocol::ServiceUuid))); return 0; }
::Result btdrvWriteGattDescriptor(u32, bool, const BtdrvGattId *, const BtdrvGattId *c, const BtdrvGattId *d, const void *b, size_t n, u8) {
    CHECK(d->uuid.size == 2 && d->uuid.uuid[0] == 0x02 && d->uuid.uuid[1] == 0x29 && n == 2 && ((const u8 *)b)[0] == 1);
    if (Same(c->uuid, U(switch2::protocol::InputReport05Uuid))) g.input_on = true; else if (Same(c->uuid, U(g.padded ? switch2::protocol::GetExtResponseUuid(g.pid) : switch2::protocol::ResponseUuid))) g.resp_on = true;
    BtdrvBleEventInfo i{}; i.client_notify.conn_id = 7; i.client_notify.op_type = BtdrvGattOperationType_DescriptorWrite; i.client_notify.char_uuid = c->uuid; Push(BtdrvBleEventType_ClientNotify, i, 30); return 0; }
::Result btdrvWriteGattCharacteristic(u32, bool, const BtdrvGattId *, const BtdrvGattId *c, const void *b, size_t n, u8, bool r) {
    if (Same(c->uuid, U(switch2::protocol::GetVibrationUuid(g.pid)))) { CHECK(n == 42 && !r && g.connected && (g.features & 0x20)); auto *v = (const u8 *)b; ++g.vib; std::memcpy(g.vib_data, v, 42); CHECK(g.vib_last == 0 || sim::now_ms - g.vib_last >= 8); g.vib_last = sim::now_ms; const bool loud = (v[3] & 0xfc) || (v[4] & 0xf) || (v[5] & 0xc0) || v[6] || (v[0x13] & 0xfc) || (v[0x14] & 0xf) || (v[0x15] & 0xc0) || v[0x16]; g.vib_loud += loud; return 0; }
    { auto *k = (const u8 *)b; if (k[0] == 0x0c && k[3] == 4) g.features = k[8]; if (k[0] == 9) g.lights = k[8]; if (k[0] == 0x0a && k[3] == 2) g.sample = k[8]; }
    CHECK(Same(c->uuid, U(switch2::protocol::CommandUuid)) && !r && g.resp_on); ++g.commands; auto *q = (const u8 *)b; if (q[0] == 0x15) { g.pairing += '0' + q[3]; if (q[3] == 1) { const u8 want[] = { 0, 2, 0x55, 0x44, 0x33, 0x22, 0x11, 0x98, 0x54, 0x44, 0x33, 0x22, 0x11, 0x98 }; CHECK(n == 22 && !std::memcmp(q + 8, want, 14)); } } CHECK(q[1] == 0x91 && q[5] == n - 8);
    if (g.silent_responses || (g.lose_every && g.commands % g.lose_every == 0)) return 0;
    std::vector<u8> a(g.padded ? 14 : 0, 0); a.insert(a.end(), { q[0], 1, 1, q[3], 0x10, 0x78, 0, 0 });
    if (q[0] == 2) { a.insert(a.end(), { 0x40, 0, 0, 0, q[12], q[13], q[14], q[15] }); std::string f(128, 'f'); u32 ad = q[12] | q[13] << 8 | q[14] << 16;
        if (ad == 0x13000) f = "010048454a373130303131323132343700007e056920010601232323a0a0a0e6e6e6323232ffffffffffffffffffffffffffffffffffffffffffffffffffffff"; if (ad == 0x13080) f = "01add99a555665a0000aa0000ae2200ee2200e9aadd99aadd90aa5500aa5502ff6622ff6620affffb367832e665e3a065fffffffffffffffffffffffffffffff"; if (ad == 0x130c0) f = "01add99a555665a0000aa0000ae2200ee2200e9aadd99aadd90aa5500aa5502ff6622ff6620affff2c0884d165632a2662ffffffffffffffffffffffffffffff";
        auto v = Hex(f); a.insert(a.end(), v.begin(), v.end()); } else a.insert(a.end(), 4, 0);
    BtdrvBleEventInfo i{}; i.client_notify.conn_id = 7; i.client_notify.op_type = BtdrvGattOperationType_Notification; i.client_notify.char_uuid = U(g.padded ? switch2::protocol::GetExtResponseUuid(g.pid) : switch2::protocol::ResponseUuid); i.client_notify.size = a.size(); std::memcpy(i.client_notify.data, a.data(), a.size()); Push(BtdrvBleEventType_ClientNotify, i, 30); return 0; }
::Result btdrvReadGattCharacteristic(u32, bool, const BtdrvGattId *, const BtdrvGattId *c, u8) { CHECK(Same(c->uuid, U(switch2::protocol::GetNativeReportUuid(g.pid)))); BtdrvBleEventInfo i{}; i.client_notify.conn_id = 7; i.client_notify.op_type = BtdrvGattOperationType_CharacteristicRead; i.client_notify.char_uuid = c->uuid; i.client_notify.size = 63; i.client_notify.data[1] = 0x10; if (!g.silent_responses) Push(BtdrvBleEventType_ClientNotify, i, 30); return 0; }
::Result hiddbgInitialize(void) { return 0; } void hiddbgExit(void) { }
::Result hiddbgAttachHdlsWorkBuffer(HiddbgHdlsSessionId *, void *b, size_t n) { CHECK(((size_t)b & 0xfff) == 0 && n == 0x1000); return 0; }
::Result hiddbgAttachHdlsVirtualDevice(HiddbgHdlsHandle *h, const HiddbgHdlsDeviceInfo *i) { CHECK(!g.attached); ++g.attaches; g.attached = true; g.device = *i; h->handle = 9; return 0; }
::Result hiddbgDetachHdlsVirtualDevice(HiddbgHdlsHandle) { CHECK(g.attached); g.attached = false; return 0; }
::Result hiddbgDumpHdlsStates(HiddbgHdlsSessionId, HiddbgHdlsStateList *l) { *l = {}; l->total_entries = 2; l->entries[0].handle.handle = 1; l->entries[0].state.indicator = 1; if (g.attached) { l->entries[1].handle.handle = 9; l->entries[1].state.indicator = g.indicator; } return 0; }
::Result hiddbgSetHdlsState(HiddbgHdlsHandle h, const HiddbgHdlsState *s) { if (g.drop_device) { g.drop_device = false; g.attached = false; return 0x1c24ca; } CHECK(g.attached && h.handle == 9); g.state = *s; ++g.states; return 0; }
}
/* The Pro Controller 2 as a regular controller instead of a hid:dbg one. */
static int RunNative(int n) {
    static const char *names[] = { "regular controller: connect, use, rumble", "regular controller: drops out, then pairs again", "regular controller: the system disconnects it", "regular controller: sleep and wake up", "regular controller: system didn't ask for its controllers yet, falls back", "regular controller: can't be set up, falls back", "regular controller: Joy-Con 2 still use the other way", "regular controller: lost without notice", "regular controller: C button changes the rumble mode" };
    if (n >= (int)std::size(names)) return -1;
    std::printf("%s\n", names[n]);
    mitm::g_config.switch2.native_pro_controller = true; g.refuse_register = true; g.system_clients = 4; g.end = 50'000; g_native.lights = 1;
    if (n == 1) g.reports_until_drop = 100; if (n == 4) g_native.available = false; if (n == 5) g_native.fails = true; if (n == 6) g.pid = 0x2067, g.padded = false; if (n == 7) g.silent_drop = true, g.reports_until_drop = 100;
    Clients(true); switch2::Launch(); g_inq.open = true;
    const bool native = n < 4 || n > 6;
    g.on_step = [n] {
        const auto t = sim::now_ms;
        if (n == 0 && t > 15'000 && t < 18'000 && t % 60 == 0) for (auto &m : g_native.motors) m.Push({ 20000, 0, 400, 480 }, t), switch2::NotifyVibration();
        if (n == 0 && t > 18'000 && g.calls == 0) { ++g.calls; CHECK(g.vib_loud > 40 && g.lights == 1); for (auto &m : g_native.motors) m.Push({}, t); g_native.lights = 2; }
        if (n == 2 && t > 20'000 && g.calls == 0) { ++g.calls; CloseScreen(); BtdrvAddress other = { { 1, 2, 3, 4, 5, 6 } }; switch2::RequestDisconnect(other); CHECK(g_native.listed); switch2::RequestDisconnect({ { 0x98, 0xe2, 0x55, 1, 2, 3 } }); }
        if (n == 2 && t > 21'000 && g.calls == 1) { ++g.calls; CHECK(!g_native.listed && g.disconnects == 1); }
        if (n == 2 && t > 30'000) g.call_us = true;
        if (n == 3 && t > 20'000) CloseScreen(), g.call_us = true;
        if (n == 3 && t > 24'000 && g.calls == 0) { ++g.calls; switch2::NotifyPowerState(false); }
        if (n == 3 && t > 26'000 && t < 30'000) CHECK(!g_native.listed && !g_scanner.on);
        if (n == 3 && t > 30'000 && g.calls == 1) { ++g.calls; switch2::NotifyPowerState(true); }
        if (n == 8) g.buttons = t > 15'000 && t < 15'100 ? 1u << 14 : 0;
        if (t > 40'000) { g.buttons = switch2::protocol::Button_A; CloseScreen(); }
    };
    try { os::g_entry(nullptr); } catch (Done &) { }
    CHECK(g_btm_aborts == 0 && g_inq.restarts == 0 && g_native.listed == native && g.attached == !native);
    if (native) { CHECK(g.attaches == 0 && g_native.updates > 1000 && g_native.last.buttons == switch2::protocol::Button_A && g_native.last.has_motion && g_motion.count == 0); } else { CHECK(g_native.updates == 0 && g.states > 100 && g.attaches == 1); }
    if (n == 0) CHECK(g.lights == 2 && g_native.added == 1 && g_native.removed == 0 && sim::now_ms - g.vib_last > 5000); if (n == 1 || n == 2 || n == 3 || n == 7) CHECK(g_native.added == 2 && g_native.removed == 1 && g.connects == 2); if (n == 8) CHECK(g.vib_loud > 4 && g.vib_loud < 30);
    return g_failures;
}
static int Run(int n) {
    static const char *names[] = { "Pro Controller 2, ideal", "Joy-Con 2 (L)", "Joy-Con 2 (R)", "big-endian UUIDs", "every 3rd reply lost", "no replies at all", "discovery only when asked", "controller calling its own Switch 2", "never connects", "drops out, then pairs again", "console never searches", "registration refused, borrow a system slot (as seen on 21.0.0)", "registration refused, no system slots seen", "system already scanning when pairing starts, restarts its scan later", "scanner already busy with a scan we never saw start", "borrowed slots refused too", "link also reported to the system's other clients", "events trailing in after a disconnect", "system has an LE device of its own", "system scans and core events while connected", "disconnect reported without an address", "system starts scanning while we are (e.g. on leaving the pairing screen)", "connection lost without notice, paired again", "connection lost without notice after pairing is over", "known controller calls this console, no pairing screen", "known controller calls another console", "system restarts BLE while connected", "system restarts BLE while connected, screen closed first", "sleep and wake up, controller calls again", "remembering switched off", "system restarts BLE, then sleeps before it is back", "pairing screen left open for a minute", "pairing screen open, nothing to pair", "system drops the virtual controller, button brings it back", "vibration reaches the right controller", "vibration for another player", "vibration left on by a game", "rumble and motion switched off", "motion: at rest, then turning", "vibration pulse shorter than the time between packets", "C button changes the rumble mode" };
    if (n >= (int)std::size(names)) return RunNative(n - (int)std::size(names));
    std::printf("%s\n", names[n]);
    if (n == 1) { g.pid = 0x2067; g.padded = false; } if (n == 2) { g.pid = 0x2066; g.padded = false; } if (n == 3) g.big_endian = true; if (n == 4) g.lose_every = 3; if (n == 5) g.silent_responses = true; if (n == 6) g.no_service_until_asked = true; if (n == 7) g.reconnect_adv = true; if (n == 8) g.never_connect = true, g.end = 60'000; if (n == 9) g.reports_until_drop = 100;
    if (n == 11) g.refuse_register = true, g.system_clients = 4; if (n == 12) g.refuse_register = true, g.end = 60'000; if (n == 13) { g.refuse_register = true, g.system_clients = 4, g.system_scans = true; } if (n == 21) g.system_scans = true; if (n == 22) g.silent_drop = true, g.reports_until_drop = 100; if (n == 23) g.silent_drop = true, g.reports_until_drop = 1800, g.end = 60'000; if (n >= 24) g.end = 70'000; if (n == 32) g.never_advertise = true; if (n == 37) mitm::g_config.general = { false, false }; if (n == 24 || n == 25) { switch2::storage::g_file = { 1, { { 0x98, 0xe2, 0x55, 1, 2, 3 } } }; (n == 24 ? g.call_us : g.reconnect_adv) = true; } if (n == 29) mitm::g_config.switch2.remember = false; if (n == 14) g_scanner.on = true; if (n == 15) g.refuse_register = g.connect_fails = true, g.system_clients = 4;
    if (n >= 16) g.refuse_register = true, g.system_clients = 4; if (n == 16) g.other_clients = true; if (n == 17) g.late_events = true, g.reports_until_drop = 100; if (n == 18) g.system_device = true; if (n == 20) g.no_address = true, g.reports_until_drop = 100;
    Clients(true);
    if (n == 13) { BtmCall(57); BtmCall(61, true); BtmCall(55); }
    switch2::Launch(); CHECK(os::g_entry != nullptr);
    if (n != 10 && n != 24 && n != 25) g_inq.open = true;
    g.on_step = [n] { if (n == 19 && sim::now_ms > 24'500 && g.calls++ == 0) {
            CHECK(g.attached);
            CHECK(switch2::HandleSystemCall(58, false, 0x29e71).GetValue() == 0); CHECK(switch2::HandleSystemCall(55, false, 0).GetValue() == 0); CHECK(switch2::HandleSystemCall(47, false, 0x29e71).GetValue() == 0x29e71);
            BtdrvBleEventInfo r{}; r.scan_result.status = 2; r.scan_result.count = 1; CHECK(!switch2::HandleBleEvent(BtdrvBleEventType_ScanResult, &r)); switch2::HandleSystemCall(56, false, 0); CHECK(switch2::HandleBleEvent(BtdrvBleEventType_ScanResult, &r));
            BtdrvEventInfo e{}; e.connection.v12.addr = { { 0x98, 0xe2, 0x55, 1, 2, 3 } }; CHECK(switch2::HandleCoreEvent(BtdrvEventType_Connection, &e)); e.connection.v12.addr.address[0] = 1; CHECK(!switch2::HandleCoreEvent(BtdrvEventType_Connection, &e));
            BtdrvHidEventInfo h{}; h.connection.v12.addr = { { 0x98, 0xe2, 0x55, 1, 2, 3 } }; CHECK(switch2::HandleHidEvent(BtdrvHidEventType_Connection, &h)); h.connection.v12.addr.address[0] = 1; CHECK(!switch2::HandleHidEvent(BtdrvHidEventType_Connection, &h));
            /* a backlog of reports must collapse into the newest one */
            const int before = g.states; for (int i = 0; i < 20; ++i) { BtdrvBleEventInfo q{}; auto &m = q.client_notify; m.conn_id = 7; m.op_type = BtdrvGattOperationType_Notification; m.char_uuid = U(switch2::protocol::InputReport05Uuid); m.size = 63; m.data[4] = i == 19 ? 0x04 : 0x08; CHECK(switch2::HandleBleEvent(BtdrvBleEventType_ClientNotify, &q)); } g.expect_states = before; }
        if (n == 33) { if (sim::now_ms > 15'000 && g.calls == 0) { ++g.calls; g.drop_device = true; g.buttons = 8; } if (sim::now_ms > 17'000 && g.calls == 1) { ++g.calls; CHECK(!g.attached && g.attaches == 1); g.buttons = 0xe0000000; } if (sim::now_ms > 18'000 && g.calls == 2) { ++g.calls; CHECK(!g.attached); g.buttons = 0xe0000040; } if (sim::now_ms > 18'200 && g.calls == 3) { ++g.calls; CHECK(g.attached && g.attaches == 2 && (g.state.buttons & HidNpadButton_R)); } }
        if (n == 34 || n == 35) { const u32 p = n == 34 ? 1 : 0; if (sim::now_ms > 15'000 && sim::now_ms < 18'000 && sim::now_ms % 60 == 0) { switch2::SetVibration(3 | p << 8, 0.5f, 160.0f, 0.0f, 320.0f); switch2::SetVibration(3 | p << 8 | 1 << 16, 0.0f, 160.0f, 1.0f, 320.0f); } if (sim::now_ms >= 18'000 && g.calls == 0) { ++g.calls; if (n == 34) { CHECK(g.vib_loud > 100); auto A = [](const u8 *v) { return std::make_pair(v[2] >> 2 | (v[3] & 15) << 6, v[4] >> 6 | v[5] << 2); }; CHECK(g.vib_data[1] >> 4 == 5 && A(g.vib_data + 1) == std::make_pair(511, 2) && A(g.vib_data + 0x11) == std::make_pair(2, 380)); } for (int m = 0; m < 2; ++m) switch2::SetVibration(3 | p << 8 | m << 16, 0, 160, 0, 320); g.expect_states = g.vib_loud; } }
        if (n == 39 && sim::now_ms > 15'000 && g.calls < 10 && sim::now_ms % 600 == 0) { ++g.calls; switch2::SetVibration(3 | 1 << 8, 1.0f, 200, 0, 320); switch2::SetVibration(3 | 1 << 8, 0, 160, 0, 320); }
        if (n == 40) g.buttons = sim::now_ms > 15'000 && sim::now_ms < 15'100 ? 1u << 14 : 0;
        if (n == 36 && sim::now_ms > 15'000 && g.calls == 0) { ++g.calls; switch2::SetVibration(3 | 1 << 8, 1.0f, 160, 1.0f, 320); }
        if (n == 38 && sim::now_ms > 15'000 && g.calls == 0) { ++g.calls; CHECK(g_motion.player == 1 && g_motion.sensor == mitm::hid::Sensor::FullKey && std::abs(g_motion.last.angle[2]) < 0.001f && std::abs(g_motion.last.acceleration[2] + 1.0f) < 0.01f); g.gyro[2] = 5 + 1475; /* 90 degrees per second */ }
        if (n == 38 && sim::now_ms > 19'000 && g.calls == 1) { ++g.calls; CHECK(std::abs(g_motion.last.angle[2] - 1.0f) < 0.02f && std::abs(g_motion.last.angle[0]) < 0.01f && std::abs(g_motion.last.angular_velocity[2] - 0.25f) < 0.01f); g.gyro[2] = 5; }
        if (n >= 26 && n < 33 && sim::now_ms > 20'000) g.call_us = true;
        if (n == 27 && sim::now_ms > 15'000) CloseScreen();
        if (n == 26 || n == 27 || n == 30) { if (sim::now_ms > 22'000 && g.calls == 0) { ++g.calls; BtmCall(48); CHECK(g_ble_offs == 1); Clients(false); } if (n != 30 && sim::now_ms > 24'000 && g.calls == 1) { ++g.calls; BtmCall(47); Clients(true); BtmCall(98); BtmCall(61, true); BtmCall(57); } }
        if (n == 28 || n == 30) { if (sim::now_ms > 24'000 && g.calls == (n == 30)) { ++g.calls; switch2::NotifyPowerState(false); if (n == 30) CHECK(g_ble_offs == 1); } if (sim::now_ms > 26'000 && sim::now_ms < 30'000) CHECK(!g.attached && !g_scanner.on); if (sim::now_ms > 30'000 && g.calls == 1 + (n == 30)) { ++g.calls; if (n == 30) { BtmCall(47); Clients(true); } switch2::NotifyPowerState(true); } }
        if (sim::now_ms > 25'000) { g.buttons = switch2::protocol::Button_A | switch2::protocol::Button_ZL | switch2::protocol::Button_Home | switch2::protocol::Button_GL; g.stick[0] = 0xfff; g.stick[2] = 0; if (n != 8 && (n < 31 || n > 32)) CloseScreen(); } };
    try { os::g_entry(nullptr); } catch (Done &) { }
    const bool works = n <= 6 || n == 9 || n == 11 || n == 13 || n == 14 || (n >= 16 && n != 23 && n != 25 && n != 32);
    CHECK(g.attached == works); CHECK(g_btm_aborts == 0); if (n == 11) CHECK(g.client == 4 && g.registrations == 0 && !g.managed);
    if (works) {
        CHECK(g.states > 100); CHECK(g.state.battery_level == (g.silent_responses ? 4 : 2)); CHECK((g.state.buttons & (HidNpadButton_A | HidNpadButton_ZL | HiddbgNpadButton_Home)) == (HidNpadButton_A | HidNpadButton_ZL | HiddbgNpadButton_Home));
        if (n == 19) CHECK(g.expect_states > 0); CHECK(!(g.state.buttons & ~(u64)(HidNpadButton_A | HidNpadButton_ZL | HiddbgNpadButton_Home)));
        CHECK((g.pid == 0x2066) == (g.state.analog_stick_l.x == 0)); CHECK((g.pid == 0x2067) == (g.state.analog_stick_r.x == 0)); if (g.pid != 0x2066) CHECK(g.state.analog_stick_l.x > 32000); if (g.pid != 0x2067) CHECK(g.state.analog_stick_r.x < -32000);
        CHECK(g.device.deviceType == (g.pid == 0x2067 ? HidDeviceType_JoyLeft2 : g.pid == 0x2066 ? HidDeviceType_JoyRight1 : HidDeviceType_FullKey3)); if (n == 0) CHECK((g.device.singleColorBody & 0xffffff) == 0x232323);
        if (n == 13 || n == 14 || n == 21) CHECK(g_scanner.on); else if (n != 31) CHECK(!g_scanner.on); if (n == 13 || n == 21) CHECK(g_scanner.filter && g_scanner.conditions == 1);
    }
    if (n == 24) CHECK(g.pairing == "" && g.connects == 1 && switch2::storage::g_saves == 0); CHECK(g_inq.restarts == 0); if (n >= 33) { CHECK(g.connects == 1); CHECK(n == 37 ? g.features == 3 && g.sample == 0 && g.vib == 0 && g.state.attribute == 0 : g.features == 0x27 && g.sample == 3 && g.lights == 3 && g.state.attribute == 3); } if (n == 34) CHECK(g.expect_states > 0 && g.vib_loud <= g.expect_states + 1 && sim::now_ms - g.vib_last > 5000); if (n == 35) CHECK(g.vib_loud == 0); if (n == 39) CHECK(g.calls == 10 && g.vib_loud == 10); if (n == 40) CHECK(g.vib_loud > 4 && g.vib_loud < 30); if (n == 36) CHECK(g.vib_loud > 150 && g.vib_loud < 380 && sim::now_ms - g.vib_last > 5000); if (n == 31 || n == 32) CHECK(g_inq.real_done >= 3 && g_inq.turns >= 3); if (n == 31) CHECK(g.connects == 1); if (n == 25 || n == 32) CHECK(g.connects == 0); if (n == 29) CHECK(g.connects == 1); if (n == 26 || n == 27 || n == 28 || n == 30) CHECK(g.connects == 2 && g.pairing == "1423"); if (n == 29) CHECK(g.pairing == ""); if (n == 0 || n == 1 || n == 2 || n == 31) CHECK(g.pairing == "1423" && switch2::storage::g_file.count == 1); if (n == 5) CHECK(g.pairing == "111" && switch2::storage::g_file.count == 0);
    if (n == 7) CHECK(g.connects == 0); if (n == 8) CHECK(g.connects >= 3); if (n == 9 || n == 22) CHECK(g.connects == 2); if (n == 23) CHECK(g.connects == 1 && g.disconnects == 1 && g.states > 1000); if (n == 10) CHECK(g.registrations == 0 && g.connects == 0);
    return g_failures;
}
int main(int c, char **v) { g_verbose = c > 2; const int r = Run(std::atoi(v[1])); if (r > 0) std::printf("%s", g_verbose ? "" : g_log.c_str()); return r < 0 ? 99 : r != 0; }
