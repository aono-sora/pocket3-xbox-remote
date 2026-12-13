// Derived from esp32-xbox-ble (https://github.com/CaptCanadaMan/esp32-xbox-ble),
// MIT License, Copyright (c) 2026 Andrew Horsburgh. Modified for this project.
// See THIRD_PARTY.md.
#pragma once

// Xbox BLE controller input source - hardware wrapper around NimBLE-Arduino
// for connecting to and reading from an Xbox Series X/S Wireless Controller.
//
// Scope: INPUT ONLY. This reads the full controller - both sticks, both
// triggers, the D-pad, and every button (A/B/X/Y, LB/RB, View/Menu/Xbox/
// Share, and the stick clicks L3/R3). It does not transmit output reports,
// so rumble / force-feedback and the LED ring are out of scope - a deliberate
// future second pass (output reports over the same GATT link). Controller
// battery level is likewise not surfaced.
//
// The pure-logic portions live in `comm/xbox_source_logic.{h,cpp}` (deadzone,
// arming predicate, stick-to-velocity math, button-edge detection) and
// `comm/xbox_hid_parser.{h,cpp}` (HID report byte-layout parsing). This file
// is just the BLE plumbing: scan, pair, discover, subscribe, deliver bytes
// to the parser, expose a thread-safe snapshot to the main loop.
//
// Native build safety: the entire body of this header and the implementation
// .cpp are `#ifdef ARDUINO` guarded - the file compiles to an empty
// translation unit on the native test environment, same pattern as
// `hal/motor.cpp` and `hal/encoder.cpp`.
//
// Concurrency model:
//   - BLE notification callbacks run on NimBLE's host task
//   - The main loop runs on Arduino's loop task
//   - The latest parsed ControllerState is protected by a portMUX spinlock
//     so reads from the main loop never see a torn write from a notification
//   - State machine transitions happen in update(), called from the main loop
//   - The notification callback only writes to the snapshot + a timestamp
//
// Debug option: define DEBUG_BLE_BYTES at build time (e.g., via
// `-DDEBUG_BLE_BYTES` in platformio.ini) to dump raw notification bytes to
// the USB serial port on every notification. Use this during first bench
// bring-up to confirm the HID layout matches `kXboxSeriesLayout`.

#ifdef ARDUINO

#include <cstdint>

#include "controller_state.h"
#include "xbox_hid_parser.h"

class NimBLEAdvertisedDevice;

namespace xbox_source {

// Every advertisement seen by the shared scanner is offered here first,
// so another BLE client (the Pocket 3 link) can use the same scan.
void set_scan_observer(void (*observer)(const NimBLEAdvertisedDevice*));

// Public connection-state enumeration. Internal state machine has more
// granularity; this exposes the user-meaningful summary.
enum class ConnectionState : uint8_t {
    Uninitialized,   // init() not yet called
    Scanning,        // not connected; looking for the controller
    Connecting,      // device found, connect in progress
    Connected,       // connected; subscribed to HID notifications; receiving data
    Disconnected,    // was connected, now isn't; will return to Scanning
};

class ControllerSource {
public:
    ControllerSource();
    ~ControllerSource();

    // Initialise NimBLE-Arduino, configure security for Just Works pairing,
    // and start scanning. Returns false on any setup failure (e.g., NimBLE
    // init).
    bool init();

    // Pump the state machine. Must be called regularly from the main loop.
    // Handles deferred connect / GATT discovery / re-scan after disconnect.
    void update();

    // Thread-safe snapshot of the latest parsed ControllerState. Returns a
    // zero-initialised state if no controller has connected yet.
    ControllerState latest_state(uint32_t* event_ms = nullptr) const;

    // Consume the next LB/RB edge in notification order. Zero means empty.
    int take_speed_step();

    // Consume the next D-pad up (+1) / down (-1) edge. Zero means empty.
    int take_dead_step();

    // Most recent connection state.
    ConnectionState connection_state() const;

    bool is_connected() const;

    // Monotonic millis() timestamp of the most recent HID notification.
    // The safety state machine uses this for heartbeat detection - when no
    // notifications have arrived for a while, the safety state machine
    // declares a HEARTBEAT_TIMEOUT and motors are cut.
    uint32_t last_event_ms() const;

    // The HID layout used to parse notifications. Default-initialised to
    // `kXboxSeriesLayout`; can be overridden by the caller before init()
    // if bench validation reveals a different layout is needed.
    void set_layout(const HIDReportLayout& layout);

private:
    // Called from the NimBLE host task when a HID report notification arrives.
    // Parses, stores into the protected snapshot, and updates the timestamp.
    void on_notification(const uint8_t* data, size_t length);

    // NimBLE-Arduino objects are pImpl'd to avoid leaking NimBLE types into
    // the header. The opaque pointers are managed in the .cpp.
    struct Impl;
    Impl* impl_;
};

}  // namespace xbox_source

#endif  // ARDUINO
