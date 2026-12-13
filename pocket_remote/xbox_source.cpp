// Derived from esp32-xbox-ble (https://github.com/CaptCanadaMan/esp32-xbox-ble),
// MIT License, Copyright (c) 2026 Andrew Horsburgh. Modified for this project.
// See THIRD_PARTY.md.
// Xbox BLE controller input source - NimBLE-Arduino implementation.
// Native-build safe: entire body guarded by ARDUINO.

#ifdef ARDUINO

#include "xbox_source.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

#include <cstring>

namespace xbox_source {

namespace {
void (*scan_observer)(const NimBLEAdvertisedDevice*) = nullptr;

// --- Static BLE-protocol constants -------------------------------------

// HID Service and Report characteristic UUIDs per Bluetooth GATT spec.
constexpr uint16_t HID_SERVICE_UUID        = 0x1812;
constexpr uint16_t HID_REPORT_CHAR_UUID    = 0x2A4D;

// Device name filter. Xbox Series X/S controllers advertise this name
// when in pairing/discovery mode. If a controller variant uses a
// different name string, adjust here.
constexpr const char* TARGET_DEVICE_NAME   = "Xbox Wireless Controller";

// Minimum HID report length we'll accept as "looks like an input report."
// Series X/S input reports are 16 bytes; reports shorter than this are
// likely output or feature reports we don't care about.
constexpr size_t MIN_INPUT_REPORT_BYTES    = 14;

// Internal state machine - finer-grained than the public ConnectionState.
enum class InternalState : uint8_t {
    Uninitialized,
    Scanning,
    Connecting,       // device found; client->connect() pending in update()
    Discovering,      // connected; doing GATT service discovery
    Subscribing,      // service found; subscribing to HID notifications
    Connected,        // subscribed; receiving notifications
};

// Map internal state to the public-facing connection state.
ConnectionState to_public(InternalState s) {
    switch (s) {
        case InternalState::Uninitialized: return ConnectionState::Uninitialized;
        case InternalState::Scanning:      return ConnectionState::Scanning;
        case InternalState::Connecting:
        case InternalState::Discovering:
        case InternalState::Subscribing:   return ConnectionState::Connecting;
        case InternalState::Connected:     return ConnectionState::Connected;
    }
    return ConnectionState::Uninitialized;
}

}  // namespace

// --- Impl struct -------------------------------------------------------

struct ControllerSource::Impl {
    // Configuration
    HIDReportLayout layout = kXboxSeriesLayout;

    // NimBLE objects (lifetime managed by NimBLE, we hold raw pointers)
    NimBLEClient*           client          = nullptr;
    NimBLEAddress           target_address;
    bool                    have_target     = false;

    // Internal state machine
    InternalState           state           = InternalState::Uninitialized;

    // Snapshot state (protected by mutex). Accessed from both NimBLE host
    // task (notification callback) and Arduino loop task (accessors +
    // update()).
    mutable portMUX_TYPE    snapshot_mux    = portMUX_INITIALIZER_UNLOCKED;
    ControllerState         latest_state;
    int8_t speed_steps[16] = {};
    uint8_t speed_read = 0, speed_write = 0;
    int8_t dead_steps[16] = {};
    uint8_t dead_read = 0, dead_write = 0;
    uint32_t                last_event_ms   = 0;

    // Sub-callback classes - defined below.
    class XboxScanCallbacks;
    class XboxClientCallbacks;

    XboxScanCallbacks*   scan_callbacks   = nullptr;
    XboxClientCallbacks* client_callbacks = nullptr;
};

// --- Scan callbacks ----------------------------------------------------
//
// NimBLE calls onResult() for each advertising packet we receive while
// scanning. We filter by device name and, on match, stash the address
// and signal the main loop's update() to proceed with connection.

class ControllerSource::Impl::XboxScanCallbacks : public NimBLEScanCallbacks {
public:
    explicit XboxScanCallbacks(Impl* impl) : impl_(impl) {}

    void onResult(const NimBLEAdvertisedDevice* dev) override {
        if (scan_observer) scan_observer(dev);

        if (!dev->haveName()) return;
        const std::string name = dev->getName();
        if (name != TARGET_DEVICE_NAME) return;

        Serial.printf("[xbox] Found target device: %s @ %s, RSSI %d\n",
                      name.c_str(),
                      dev->getAddress().toString().c_str(),
                      dev->getRSSI());

        // Stash address + signal connect. Do NOT call connect() from here -
        // it can block, and we're on the BLE host task. update() handles it.
        impl_->target_address = dev->getAddress();
        impl_->have_target    = true;

        // Stop scanning now that we have a target. update() will restart
        // scanning if the connection fails or gets dropped.
        NimBLEDevice::getScan()->stop();
    }

private:
    Impl* impl_;
};

// --- Client callbacks --------------------------------------------------
//
// NimBLE invokes these on connection events. We use onDisconnect to reset
// state and trigger a re-scan via update().

class ControllerSource::Impl::XboxClientCallbacks : public NimBLEClientCallbacks {
public:
    explicit XboxClientCallbacks(Impl* impl) : impl_(impl) {}

    void onConnect(NimBLEClient* /*c*/) override {
        Serial.println("[xbox] Connected");
    }

    void onDisconnect(NimBLEClient* /*c*/, int reason) override {
        Serial.printf("[xbox] Disconnected (reason=%d)\n", reason);
        portENTER_CRITICAL(&impl_->snapshot_mux);
        impl_->state = InternalState::Scanning;
        impl_->latest_state = ControllerState{};
        impl_->last_event_ms = 0;
        impl_->speed_read = impl_->speed_write = 0;
        impl_->dead_read = impl_->dead_write = 0;
        portEXIT_CRITICAL(&impl_->snapshot_mux);
        impl_->have_target = false;
    }

private:
    Impl* impl_;
};

// --- Public API: lifecycle ---------------------------------------------

ControllerSource::ControllerSource() : impl_(new Impl()) {}

ControllerSource::~ControllerSource() {
    if (impl_) {
        delete impl_->scan_callbacks;
        delete impl_->client_callbacks;
        delete impl_;
        impl_ = nullptr;
    }
}

void set_scan_observer(void (*observer)(const NimBLEAdvertisedDevice*)) {
    scan_observer = observer;
}

bool ControllerSource::init() {
    if (!impl_) return false;

    Serial.println("[xbox] NimBLE init...");
    NimBLEDevice::init("pi-bot");
    Serial.println("[xbox-dbg] init done");

    // Security: bond, no MITM, secure connections enabled. IO capability
    // "no input no output" → Just Works pairing (no PIN entry needed),
    // which is what the Xbox controller expects.
    NimBLEDevice::setSecurityAuth(true /*bond*/, false /*mitm*/, true /*sc*/);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    Serial.println("[xbox-dbg] security set");

    impl_->scan_callbacks   = new Impl::XboxScanCallbacks(impl_);
    impl_->client_callbacks = new Impl::XboxClientCallbacks(impl_);
    Serial.println("[xbox-dbg] callbacks allocated");

    NimBLEScan* scan = NimBLEDevice::getScan();
    Serial.printf("[xbox-dbg] scan ptr=%p\n", scan);
    // DIAGNOSTIC: flip wantDuplicates to true so we see every single ad packet,
    // not deduplicated. Lots of log spam in dense environments; revert once
    // pairing works.
    scan->setScanCallbacks(impl_->scan_callbacks, true);
    scan->setActiveScan(true);    // get names from advertisements
    scan->setInterval(100);
    scan->setWindow(99);
    Serial.println("[xbox-dbg] scan configured");

    impl_->state = InternalState::Scanning;
    Serial.println("[xbox] Starting scan...");
    const bool started = scan->start(0, false);  // continuous; no scan-end callback
    Serial.printf("[xbox-dbg] scan.start returned %d; isScanning=%d\n",
                  started ? 1 : 0,
                  scan->isScanning() ? 1 : 0);

    return true;
}

void ControllerSource::update() {
    if (!impl_) return;

    switch (impl_->state) {
        case InternalState::Uninitialized:
            return;

        case InternalState::Scanning:
            // If a scan callback found a target, transition to Connecting.
            if (impl_->have_target) {
                impl_->state = InternalState::Connecting;
            } else if (!NimBLEDevice::getScan()->isScanning()) {
                // Scan ended without finding anything - restart.
                Serial.println("[xbox] Scan ended without match; restarting");
                NimBLEDevice::getScan()->start(0, false);
            }
            return;

        case InternalState::Connecting: {
            Serial.printf("[xbox] Connecting to %s\n",
                          impl_->target_address.toString().c_str());
            if (impl_->client == nullptr) {
                impl_->client = NimBLEDevice::createClient();
                impl_->client->setClientCallbacks(impl_->client_callbacks, false);
                // Link supervision handles loss. HID inputs may only report changes.
                impl_->client->setConnectionParams(12,24,0,120);
            }
            if (!impl_->client->connect(impl_->target_address)) {
                Serial.println("[xbox] Connect failed; back to scanning");
                impl_->state       = InternalState::Scanning;
                impl_->have_target = false;
                NimBLEDevice::getScan()->start(0, false);
                return;
            }

            // Initiate SMP pairing + bonding + encryption. The Xbox controller
            // refuses to send HID reports over an unencrypted link, so we MUST
            // do this before service discovery / subscribe. Just Works flow
            // (IO cap = NO_INPUT_OUTPUT, MITM=false) - no PIN entry needed.
            Serial.println("[xbox] Securing connection (pair + bond)...");
            if (!impl_->client->secureConnection()) {
                Serial.println("[xbox] secureConnection failed; disconnecting");
                impl_->client->disconnect();
                impl_->state       = InternalState::Scanning;
                impl_->have_target = false;
                return;
            }
            Serial.println("[xbox] Link secured");

            impl_->state = InternalState::Discovering;
            return;
        }

        case InternalState::Discovering: {
            Serial.println("[xbox] Discovering HID service...");
            NimBLERemoteService* hid =
                impl_->client->getService(NimBLEUUID(HID_SERVICE_UUID));
            if (!hid) {
                Serial.println("[xbox] HID service not found; disconnecting");
                impl_->client->disconnect();
                impl_->state = InternalState::Scanning;
                return;
            }
            impl_->state = InternalState::Subscribing;
            return;
        }

        case InternalState::Subscribing: {
            NimBLERemoteService* hid =
                impl_->client->getService(NimBLEUUID(HID_SERVICE_UUID));
            if (!hid) {
                Serial.println("[xbox] HID service vanished mid-subscribe");
                impl_->client->disconnect();
                impl_->state = InternalState::Scanning;
                return;
            }

            // Subscribe to every notify-capable Report characteristic.
            // Some controllers expose multiple Report characteristics
            // (input, output, feature) under the same UUID; we filter by
            // notify capability and rely on the parser + length check to
            // ignore reports that aren't the input we care about.
            const std::vector<NimBLERemoteCharacteristic*>& chars =
                hid->getCharacteristics(true);

            int subscribed = 0;
            for (NimBLERemoteCharacteristic* c : chars) {
                if (c->getUUID() != NimBLEUUID(HID_REPORT_CHAR_UUID)) continue;
                if (!c->canNotify()) continue;
                // The notification callback captures `this` so it can update
                // the snapshot. NimBLE-Arduino accepts std::function here.
                const bool ok = c->subscribe(
                    true,  // notifications (not indications)
                    [this](NimBLERemoteCharacteristic* /*pChar*/,
                           uint8_t* data, size_t length,
                           bool /*isNotify*/) {
                        on_notification(data, length);
                    });
                if (ok) {
                    subscribed++;
                    Serial.printf("[xbox] Subscribed to char @ handle %u\n",
                                  c->getHandle());
                }
            }

            if (subscribed == 0) {
                Serial.println("[xbox] No notify-capable Report chars found");
                impl_->client->disconnect();
                impl_->state = InternalState::Scanning;
                return;
            }

            Serial.println("[xbox] Ready");
            impl_->state = InternalState::Connected;
            return;
        }

        case InternalState::Connected:
            // Nothing to pump while connected - notifications drive state
            // updates via the callback. onDisconnect transitions us back
            // to Scanning.
            return;
    }
}

// --- Notification handler ---------------------------------------------

void ControllerSource::on_notification(const uint8_t* data, size_t length) {
    if (!impl_) return;

#ifdef DEBUG_BLE_BYTES
    Serial.printf("[xbox] notify (%u bytes):", static_cast<unsigned>(length));
    for (size_t i = 0; i < length && i < 32; ++i) {
        Serial.printf(" %02x", data[i]);
    }
    Serial.println();
#endif

    if (length < MIN_INPUT_REPORT_BYTES) {
        // Likely not an input report (could be output/feature confirmation).
        return;
    }

    ControllerState parsed;
    if (!parse_report(data, length, impl_->layout, &parsed)) {
        return;
    }

    static uint16_t previousRaw = 0xffff;
    const uint16_t rawButtons = data[13] | (data[14] << 8);
    if (rawButtons != previousRaw) {
        previousRaw = rawButtons;
        Serial.printf("[buttons] raw=%04x mapped=%04x\n",rawButtons,parsed.buttons);
    }

    portENTER_CRITICAL(&impl_->snapshot_mux);
    constexpr uint16_t bumpers=ButtonMask::LB|ButtonMask::RB;
    uint16_t held=parsed.buttons & bumpers;
    uint16_t pressed=held & ~impl_->latest_state.buttons;
    if (pressed && held!=bumpers) {
        uint8_t next=(impl_->speed_write+1)%16;
        if (next!=impl_->speed_read) {
            impl_->speed_steps[impl_->speed_write]=(pressed & ButtonMask::RB) ? 1 : -1;
            impl_->speed_write=next;
        }
    }
    // D-pad up/down edges, queued the same way so a short press is never
    // missed between two main-loop reads.
    constexpr uint16_t vertical=ButtonMask::DPAD_UP|ButtonMask::DPAD_DOWN;
    uint16_t dpadHeld=parsed.buttons & vertical;
    uint16_t dpadPressed=dpadHeld & ~impl_->latest_state.buttons;
    if (dpadPressed && dpadHeld!=vertical) {
        uint8_t next=(impl_->dead_write+1)%16;
        if (next!=impl_->dead_read) {
            impl_->dead_steps[impl_->dead_write]=(dpadPressed & ButtonMask::DPAD_UP) ? 1 : -1;
            impl_->dead_write=next;
        }
    }
    impl_->latest_state  = parsed;
    impl_->last_event_ms = millis();
    portEXIT_CRITICAL(&impl_->snapshot_mux);
}

// --- Public API: accessors --------------------------------------------

ControllerState ControllerSource::latest_state(uint32_t* event_ms) const {
    if (event_ms) *event_ms = 0;
    if (!impl_) return ControllerState{};
    portENTER_CRITICAL(&impl_->snapshot_mux);
    ControllerState snap = impl_->latest_state;
    if (event_ms) *event_ms = impl_->last_event_ms;
    portEXIT_CRITICAL(&impl_->snapshot_mux);
    return snap;
}

int ControllerSource::take_speed_step() {
    if (!impl_) return 0;
    int result=0;
    portENTER_CRITICAL(&impl_->snapshot_mux);
    if (impl_->speed_read!=impl_->speed_write) {
        result=impl_->speed_steps[impl_->speed_read];
        impl_->speed_read=(impl_->speed_read+1)%16;
    }
    portEXIT_CRITICAL(&impl_->snapshot_mux);
    return result;
}

int ControllerSource::take_dead_step() {
    if (!impl_) return 0;
    int result=0;
    portENTER_CRITICAL(&impl_->snapshot_mux);
    if (impl_->dead_read!=impl_->dead_write) {
        result=impl_->dead_steps[impl_->dead_read];
        impl_->dead_read=(impl_->dead_read+1)%16;
    }
    portEXIT_CRITICAL(&impl_->snapshot_mux);
    return result;
}

ConnectionState ControllerSource::connection_state() const {
    if (!impl_) return ConnectionState::Uninitialized;
    return to_public(impl_->state);
}

bool ControllerSource::is_connected() const {
    if (!impl_) return false;
    return impl_->state == InternalState::Connected && impl_->client->isConnected();
}

uint32_t ControllerSource::last_event_ms() const {
    if (!impl_) return 0;
    portENTER_CRITICAL(&impl_->snapshot_mux);
    uint32_t t = impl_->last_event_ms;
    portEXIT_CRITICAL(&impl_->snapshot_mux);
    return t;
}

void ControllerSource::set_layout(const HIDReportLayout& layout) {
    if (!impl_) return;
    impl_->layout = layout;
}

}  // namespace xbox_source

#endif  // ARDUINO
