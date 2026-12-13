#pragma once

// Pocket 3 Bluetooth LE link, run on the ESP32 itself so the remote works
// without a Mac. It finds any Osmo Pocket 3 (preferring the last one used),
// pairs with the fixed app identifier, wakes the camera's Wi-Fi AP and reads
// the AP name and password over BLE. The credentials stay in RAM only and
// are never printed. The BLE link is kept with the 1 Hz keepalive.
//
// The address of the last Pocket 3 is kept in NVS so that, with several
// cameras nearby, the same one is chosen again. forget() clears it.

#include <Arduino.h>

class NimBLEAdvertisedDevice;

namespace pocket_ble {

// Call once after NimBLEDevice::init() (xbox_source::init does that).
void init();

// Pump the state machine from the main loop. When allowBlocking is false,
// steps that can block for a while (connect, GATT discovery) are deferred.
void update(bool allowBlocking);

// Feed every scan result here (shared scanner with the Xbox source).
void onScanResult(const NimBLEAdvertisedDevice *dev);

// True once, when a fresh SSID/password pair has arrived over BLE.
bool takeCredentials(String &ssid, String &password);

// Re-send the Wi-Fi AP wake (53/10) if the BLE link is up.
void wake();

// Forget the remembered camera, drop the link and look for any Pocket 3.
void forget();

bool connected();

// Drop the BLE link and connect again to the same camera, as a reboot would.
void reconnect();

// True while the camera is showing its pairing approval prompt.
bool awaitingApproval();

}  // namespace pocket_ble
