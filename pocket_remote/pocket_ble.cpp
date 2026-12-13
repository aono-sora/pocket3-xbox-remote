#include "pocket_ble.h"

#include <NimBLEDevice.h>
#include <Preferences.h>

// Ported from the working Mac (lib-osmo-ble/provision.mjs) and iOS
// (Kaze Pocket3BLEManager.swift) flows:
//   connect, subscribe FFF4+FFF5, write FFF4 <- 01 00, 00/2B [04 00],
//   07/45 pairing PIN (identifier + "osmo"), then 53/10 AP wake,
//   07/07 SSID and 07/0E password queries, and 00/2B [01 01] at 1 Hz.
// DUML frames go to FFF5 as write-without-response. Requests from the
// camera (flags 0x40) are answered by mirroring them, as the apps do.

namespace pocket_ble {
namespace {

const NimBLEUUID kService("fff0");
const NimBLEUUID kFff4("fff4");
const NimBLEUUID kFff5("fff5");
const char kIdentifier[] = "001749319286102";
const char kPin[] = "osmo";
constexpr uint32_t kPreferRememberedMs = 8000;

enum class State : uint8_t { Off, Searching, Arming, Pairing, Paired };

State state = State::Off;
NimBLEClient *client = nullptr;
NimBLERemoteCharacteristic *fff4 = nullptr, *fff5 = nullptr;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool haveTarget = false;
volatile bool linkDropped = false;
NimBLEAddress target;
uint32_t searchStartedAt = 0, retryAt = 0;

std::string remembered;   // "aa:bb:cc:dd:ee:ff" or empty
uint8_t rememberedType = 0;
// After a switch, the old camera is skipped for a while so that another
// Pocket 3 nearby is chosen. If none turns up, the old one is used again.
std::string excluded;
uint32_t excludedUntil = 0;
constexpr uint32_t kExcludeMs = 60000;

// Notification bytes, filled on the BLE host task, parsed in update().
uint8_t ring[2048];
volatile uint16_t ringHead = 0, ringTail = 0;
uint8_t frame[600];
size_t frameLen = 0;

uint32_t stepAt = 0, lastKeepalive = 0, lastQuery = 0, pinSentAt = 0;
uint8_t pinTries = 0;
int pairStatus = -1;
bool paired = false, wakeSent = false, approvalLogged = false;
String gotSsid, gotPassword;
bool fresh = false;

uint16_t crc(const uint8_t *p, size_t n, uint16_t value, uint16_t poly) {
    while (n--) {
        value ^= *p++;
        for (int bit = 0; bit < 8; ++bit)
            value = (value >> 1) ^ ((value & 1) ? poly : 0);
    }
    return value;
}

bool send(uint16_t targetId, uint16_t id, uint8_t flags, uint8_t set, uint8_t cmd,
          const uint8_t *payload, size_t size) {
    if (!fff5 || size > 200) return false;
    uint8_t f[13 + 200];
    size_t len = 13 + size;
    f[0] = 0x55; f[1] = len; f[2] = ((len >> 8) & 3) | 4;
    f[3] = crc(f, 3, 0x77, 0x8c);
    f[4] = targetId; f[5] = targetId >> 8;
    f[6] = id; f[7] = id >> 8;
    f[8] = flags; f[9] = set; f[10] = cmd;
    if (size) memcpy(f + 11, payload, size);
    uint16_t c = crc(f, 11 + size, 0x3692, 0x8408);
    f[11 + size] = c; f[12 + size] = c >> 8;
    return fff5->writeValue(f, len, false);
}

void sendPin() {
    uint8_t p[1 + sizeof(kIdentifier) - 1 + 1 + sizeof(kPin) - 1];
    size_t n = 0;
    p[n++] = sizeof(kIdentifier) - 1;
    memcpy(p + n, kIdentifier, sizeof(kIdentifier) - 1); n += sizeof(kIdentifier) - 1;
    p[n++] = sizeof(kPin) - 1;
    memcpy(p + n, kPin, sizeof(kPin) - 1); n += sizeof(kPin) - 1;
    send(0x0702, 0x8092, 0x40, 0x07, 0x45, p, n);
    pinSentAt = millis();
    ++pinTries;
}

void keepalive() {
    const uint8_t p[] = {1, 1};
    send(0xf002, 0x802b, 0x40, 0x00, 0x2b, p, sizeof(p));
}

void sendWake() {
    const uint8_t p[] = {0, 0, 0, 0};
    send(0x1c02, 0x8053, 0x40, 0x53, 0x10, p, sizeof(p));
}

void query() {
    send(0x0702, 0x8007, 0x40, 0x07, 0x07, nullptr, 0);
    send(0x0702, 0x800e, 0x40, 0x07, 0x0e, nullptr, 0);
    lastQuery = millis();
}

void onNotify(NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
    portENTER_CRITICAL(&mux);
    for (size_t i = 0; i < length; ++i) {
        uint16_t next = (ringHead + 1) % sizeof(ring);
        if (next == ringTail) break;   // full: drop the rest
        ring[ringHead] = data[i];
        ringHead = next;
    }
    portEXIT_CRITICAL(&mux);
}

class ClientCallbacks : public NimBLEClientCallbacks {
    void onDisconnect(NimBLEClient *, int reason) override {
        Serial.printf("[pocket] BLE disconnected (reason=%d)\n", reason);
        linkDropped = true;
    }
} clientCallbacks;

bool statusString(const uint8_t *p, size_t n, String &out) {
    if (n < 2 || 2 + p[1] > n || !p[1]) return false;
    out = String();
    for (int i = 0; i < p[1]; ++i) out += char(p[2 + i]);
    return true;
}

void handleFrame(const uint8_t *f, size_t len) {
    uint8_t flags = f[8], set = f[9], cmd = f[10];
    const uint8_t *p = f + 11;
    size_t n = len - 13;
    if (flags == 0x40) {
        // Answer camera requests by mirroring them (swap sender/receiver).
        uint8_t appInfo[62] = {0, 'A', 'P', 'P'};
        appInfo[41] = 2; appInfo[50] = 2; appInfo[51] = 8;
        uint16_t back = f[5] | (f[4] << 8);
        uint16_t id = f[6] | (f[7] << 8);
        if (set == 0x00 && cmd == 0x81) send(back, id, 0xc0, set, cmd, appInfo, sizeof(appInfo));
        else send(back, id, 0xc0, set, cmd, p, n);
        if (set == 0x07 && cmd == 0x46) paired = true;
        return;
    }
    if (set != 0x07) return;
    if (cmd == 0x45 && n >= 1) pairStatus = n > 1 ? p[1] : p[0];
    else if (cmd == 0x46 && n >= 1 && p[0] == 1) paired = true;
    else if (cmd == 0x07) statusString(p, n, gotSsid);
    else if (cmd == 0x0e) statusString(p, n, gotPassword);
    if (pairStatus == 1) paired = true;
}

void drainNotifications() {
    for (;;) {
        uint8_t b;
        portENTER_CRITICAL(&mux);
        bool empty = ringTail == ringHead;
        if (!empty) { b = ring[ringTail]; ringTail = (ringTail + 1) % sizeof(ring); }
        portEXIT_CRITICAL(&mux);
        if (empty) return;
        if (frameLen == 0 && b != 0x55) continue;
        frame[frameLen++] = b;
        if (frameLen == 4 && crc(frame, 3, 0x77, 0x8c) != frame[3]) { frameLen = 0; continue; }
        if (frameLen < 4) continue;
        size_t len = frame[1] | ((frame[2] & 3) << 8);
        if (len < 13 || len > sizeof(frame)) { frameLen = 0; continue; }
        if (frameLen < len) continue;
        if (crc(frame, len - 2, 0x3692, 0x8408) == (frame[len - 2] | (frame[len - 1] << 8)))
            handleFrame(frame, len);
        frameLen = 0;
    }
}

void remember(const NimBLEAddress &addr) {
    std::string text = addr.toString();
    if (text == remembered) return;
    remembered = text;
    rememberedType = addr.getType();
    Preferences prefs;
    prefs.begin("pocket", false);
    prefs.putString("addr", text.c_str());
    prefs.putUChar("type", rememberedType);
    prefs.end();
    Serial.printf("[pocket] remembered this camera\n");
}

void startSearch(uint32_t delayMs) {
    state = State::Searching;
    haveTarget = false;
    fff4 = fff5 = nullptr;
    paired = false;
    wakeSent = approvalLogged = false;
    pairStatus = -1;
    pinTries = 0;
    frameLen = 0;
    gotSsid = gotPassword = String();
    lastQuery = 0;
    retryAt = millis() + delayMs;
    searchStartedAt = 0;
}

bool connectTarget() {
    NimBLEScan *scan = NimBLEDevice::getScan();
    if (scan->isScanning()) scan->stop();
    if (!client) {
        client = NimBLEDevice::createClient();
        client->setClientCallbacks(&clientCallbacks, false);
        client->setConnectTimeout(6000);
    }
    Serial.println("[pocket] connecting over BLE");
    linkDropped = false;
    if (!client->connect(target)) {
        Serial.println("[pocket] BLE connect failed");
        return false;
    }
    NimBLERemoteService *svc = client->getService(kService);
    fff4 = svc ? svc->getCharacteristic(kFff4) : nullptr;
    fff5 = svc ? svc->getCharacteristic(kFff5) : nullptr;
    if (!fff4 || !fff5 || !fff5->subscribe(true, onNotify) || !fff4->subscribe(true, onNotify)) {
        Serial.println("[pocket] FFF0 service not usable; disconnecting");
        client->disconnect();
        return false;
    }
    Serial.printf("[pocket] BLE connected mtu=%u\n", client->getMTU());
    const uint8_t arm[] = {1, 0};
    fff4->writeValue(arm, sizeof(arm), true);
    return true;
}

}  // namespace

void init() {
    Preferences prefs;
    prefs.begin("pocket", true);
    remembered = prefs.getString("addr", "").c_str();
    rememberedType = prefs.getUChar("type", 0);
    prefs.end();
    NimBLEDevice::setMTU(247);
    Serial.printf("[pocket] %s\n", remembered.empty() ? "no remembered camera; will use any Pocket 3"
                                                      : "will prefer the remembered camera");
    startSearch(0);
}

void onScanResult(const NimBLEAdvertisedDevice *dev) {
    if (state != State::Searching || haveTarget) return;
    bool match = false;
    if (dev->haveName()) {
        std::string name;
        for (char c : dev->getName()) if (isalnum((unsigned char)c)) name += tolower((unsigned char)c);
        match = name.find("pocket3") != std::string::npos;
    }
    if (!match && dev->haveManufacturerData()) {
        std::string m = dev->getManufacturerData();
        if (m.size() >= 4) {
            uint16_t company = uint8_t(m[0]) | (uint8_t(m[1]) << 8);
            uint16_t model = uint8_t(m[2]) | (uint8_t(m[3]) << 8);
            match = (company == 0x08aa || company == 0xf7aa) && model == 0x0020;
        }
    }
    if (!match) return;
    std::string address = dev->getAddress().toString();
    if (!excluded.empty()) {
        if (int32_t(millis() - excludedUntil) >= 0) excluded.clear();
        else if (address == excluded) return;
    }
    bool isRemembered = !remembered.empty() && address == remembered;
    if (!remembered.empty() && !isRemembered && searchStartedAt &&
        millis() - searchStartedAt < kPreferRememberedMs) return;
    target = dev->getAddress();
    haveTarget = true;
    Serial.printf("[pocket] found %s Pocket 3, rssi=%d\n",
                  isRemembered ? "the remembered" : "a", dev->getRSSI());
}

void update(bool allowBlocking) {
    uint32_t now = millis();
    if (linkDropped && state != State::Searching) {
        linkDropped = false;
        startSearch(1500);
    }
    switch (state) {
    case State::Off:
        return;
    case State::Searching: {
        if (int32_t(now - retryAt) < 0) return;
        if (!searchStartedAt) searchStartedAt = now | 1;
        NimBLEScan *scan = NimBLEDevice::getScan();
        if (!haveTarget) {
            if (!scan->isScanning()) scan->start(0, false);
            return;
        }
        if (!allowBlocking) return;
        if (!connectTarget()) {
            if (client && client->isConnected()) client->disconnect();
            startSearch(2000);
            return;
        }
        state = State::Arming;
        stepAt = now = millis();
        return;
    }
    default:
        break;
    }

    drainNotifications();
    if (!client || !client->isConnected()) return;

    switch (state) {
    case State::Arming:
        if (now - stepAt >= 120) {
            const uint8_t wakeSession[] = {4, 0};
            send(0xf002, 0x802b, 0x40, 0x00, 0x2b, wakeSession, sizeof(wakeSession));
            sendPin();
            state = State::Pairing;
            stepAt = now;
        }
        return;
    case State::Pairing:
        if (paired) {
            Serial.println("[pocket] paired");
            remember(target);
            state = State::Paired;
            stepAt = now;
            lastKeepalive = now;
            return;
        }
        if (pairStatus == 2 && !approvalLogged) {
            approvalLogged = true;
            Serial.println("[pocket] approve the pairing on the Pocket 3 screen");
        }
        if (pairStatus != 2 && pinTries < 3 && now - pinSentAt >= 2500) sendPin();
        if (now - stepAt > (pairStatus == 2 ? 60000u : 8000u)) {
            Serial.println("[pocket] pairing timed out; retrying");
            client->disconnect();
            startSearch(2000);
        }
        return;
    case State::Paired:
        if (now - lastKeepalive >= 1000) {
            lastKeepalive = now;
            keepalive();
        }
        if (!wakeSent && now - stepAt >= 100) {
            wakeSent = true;
            sendWake();
        }
        if (now - stepAt >= 900 && (gotSsid.isEmpty() || gotPassword.isEmpty()) &&
            (!lastQuery || now - lastQuery >= 3000))
            query();
        if (!gotSsid.isEmpty() && !gotPassword.isEmpty() && lastQuery) {
            fresh = true;
            lastQuery = 0;
            Serial.println("[pocket] Wi-Fi credentials received over BLE");
        }
        return;
    default:
        return;
    }
}

bool takeCredentials(String &ssid, String &password) {
    if (!fresh) return false;
    fresh = false;
    ssid = gotSsid;
    password = gotPassword;
    return true;
}

void wake() {
    if (state == State::Paired && client && client->isConnected()) {
        sendWake();
        Serial.println("[pocket] re-sent Wi-Fi AP wake over BLE");
    }
}

void forget() {
    excluded = connected() || state != State::Searching ? target.toString() : remembered;
    if (excluded.empty()) excluded = remembered;
    excludedUntil = millis() + kExcludeMs;
    Preferences prefs;
    prefs.begin("pocket", false);
    prefs.clear();
    prefs.end();
    remembered.clear();
    gotSsid = gotPassword = String();
    fresh = false;
    lastQuery = 0;
    if (client && client->isConnected()) client->disconnect();
    linkDropped = false;
    startSearch(500);
    Serial.println("[pocket] forgot the camera; looking for another Pocket 3 (the old one is skipped for 60 s)");
}

void reconnect() {
    if (state == State::Off) return;
    Serial.println("[pocket] reconnecting over BLE to restart the camera Wi-Fi");
    if (client && client->isConnected()) client->disconnect();
    linkDropped = false;
    startSearch(1500);
}

bool awaitingApproval() {
    return state == State::Pairing && pairStatus == 2;
}

bool connected() {
    return state == State::Paired && client && client->isConnected();
}

}  // namespace pocket_ble
