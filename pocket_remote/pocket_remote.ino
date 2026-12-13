#include <WiFi.h>
#include <WiFiUdp.h>
#include "xbox_source.h"
#include "pocket_ble.h"
#include <esp_system.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <esp_task_wdt.h>

static xbox_source::ControllerSource xbox;
static WiFiUDP udp;
static const IPAddress camera(192,168,2,1);
static uint16_t session, sequence, channel, peerAck, lastTx, rx2, rx3;
static uint16_t frameId = 0xa000;
static uint8_t counter;
static uint32_t lastHeartbeat, lastPacketAt, readyAt, lastAckProgress;
static volatile uint8_t disconnectReason;
static uint32_t poseAt;
static int16_t pitchAngle, yawAngle;
static bool ready, armed, seen2, seen3;
static unsigned received[8];
static uint32_t recordStatusAt, recordRequestedAt;
static uint8_t recordStatus;
static bool recordPending, recordTarget;
static int speedLevel=1;
// Full-stick angular speeds at 1x zoom, in degrees/second. Zooming in
// slows them by the camera's own factor. Stage 4 is near the stick maximum.
static const float speedTargets[]={6.0f,15.0f,30.0f,55.0f};
static constexpr int speedCount=sizeof(speedTargets)/sizeof(speedTargets[0]);
// Tilt centre dead area, switched with the D-pad: up widens, down narrows.
// Each level is {centre, extra at full pan}; it widens with the pan input
// so a horizontal pan does not drift up or down.
static const float tiltDeadLevels[][2]={{0.15f,0.0f},{0.20f,0.15f},{0.25f,0.20f}};
static const char *const tiltDeadNames[]={"off","1","2"};
static constexpr int tiltDeadCount=sizeof(tiltDeadLevels)/sizeof(tiltDeadLevels[0]);
static int tiltDeadLevel=1;
static uint32_t centerStarted;
static uint16_t priorButtons;
static bool buttonsPrimed;
static int lastZoom;
static uint32_t lastZoomAt;
static void put(uint8_t *p, uint16_t x) { p[0] = x; p[1] = x >> 8; }
static uint16_t get(const uint8_t *p) { return p[0] | (p[1] << 8); }

static uint16_t crc(const uint8_t *p, size_t n, uint16_t value, uint16_t poly) {
    while (n--) {
        value ^= *p++;
        for (int bit = 0; bit < 8; ++bit)
            value = (value >> 1) ^ ((value & 1) ? poly : 0);
    }
    return value;
}

static bool packet(uint8_t type, uint16_t seq, const uint8_t *body, size_t size) {
    uint8_t head[8] = {};
    put(head, 0x8000 | (size + 8));
    put(head + 2, session);
    put(head + 4, seq);
    head[6] = type;
    for (int i = 0; i < 7; ++i) head[7] ^= head[i];
    if (!udp.beginPacket(camera, 9004)) return false;
    udp.write(head, sizeof(head));
    udp.write(body, size);
    return udp.endPacket() == 1;
}

static void command(uint8_t set, uint8_t id, uint8_t target, uint8_t flags,
                    const uint8_t *data, size_t size) {
    uint8_t body[12 + 13 + 62] = {};
    if (size > 62) return;
    put(body, peerAck);
    put(body + 2, sequence);
    body[8] = ++counter;
    body[9] = 1;
    uint8_t *f = body + 12;
    f[0] = 0x55; f[1] = 13 + size; f[2] = 4;
    f[3] = crc(f, 3, 0x77, 0x8c);
    f[4] = 2; f[5] = target;
    put(f + 6, frameId++);
    f[8] = flags; f[9] = set; f[10] = id;
    memcpy(f + 11, data, size);
    put(f + 11 + size, crc(f, 11 + size, 0x3692, 0x8408));
    if (packet(5, sequence, body, 25 + size)) {
        lastTx = sequence;
        sequence += 8;
        if (!sequence) sequence = 8;
    }
}

static void ack() {
    uint8_t data[26] = {};
    put(data, rx2); put(data + 2, rx2);
    put(data + 8, rx3); put(data + 10, rx3);
    put(data + 16, peerAck); put(data + 18, lastTx);
    packet(4, 0, data, sizeof(data));
}

static bool receive(uint8_t expected) {
    bool found = false;
    for (int count = 0; count < 32 && udp.parsePacket(); ++count) {
        uint8_t p[1500];
        int n = udp.read(p, sizeof(p));
        if (n < 8 || udp.remoteIP() != camera || udp.remotePort() != 9004 ||
            get(p + 2) != session) continue;
        uint8_t type = p[6];
        found |= type == expected;
        lastPacketAt=millis();
        if (type<8) ++received[type];
        if (n >= 10 && get(p + 8)) channel = get(p + 8);
        if (type == 2 && get(p + 4)) { rx2 = get(p + 4); seen2=true; }
        if (type == 3 && get(p + 4)) { rx3 = get(p + 4); seen3=true; }
        if (type == 1 && n >= 34) {
            if (!seen2 && get(p+10)) rx2=get(p+10);
            if (!seen3 && get(p+18)) rx3=get(p+18);
            uint16_t cursor=get(p+24);
            uint16_t advance=cursor-peerAck;
            if (cursor && advance && advance<0x8000) {
                peerAck=cursor;
                lastAckProgress=millis();
            }
        }
        for (int i = 8; i + 13 <= n; ++i) {
            auto f = p + i;
            int len = f[1];
            if (f[0] != 0x55 || f[2] != 4 || len < 13 || i + len > n ||
                crc(f, 3, 0x77, 0x8c) != f[3] ||
                crc(f, len - 2, 0x3692, 0x8408) != get(f + len - 2)) continue;
            if (len >= 19 && f[9]==4 && f[10]==5) {
                pitchAngle=int16_t(get(f+11));
                yawAngle=int16_t(get(f+15));
                poseAt=millis();
            }
            if (len > 13 && f[9] == 4 && f[10] == 0x50) lastHeartbeat=millis();
            if (len > 13 && f[9] == 2 && f[10] == 0x80 && (f[11] & 1)) {
                bool active=f[11] & 0x80;
                bool settled=!(f[11] & 0x40);
                if (settled && (!recordStatusAt || (f[11] ^ recordStatus) & 0xc0))
                    Serial.printf("[record] camera reports %s\n", active ? "recording" : "idle");
                recordStatus=f[11];
                recordStatusAt=millis();
                if (recordPending && settled && active==recordTarget) recordPending=false;
            }
            if (centerStarted && len >= 15 && f[9]==4 && f[10]==0x4c && (f[8]&0x80))
                Serial.printf("[home] camera reply=%04x\n",get(f+11));
            if (len > 13 && f[9] == 2 && f[10] == 0xb8 && (f[8] & 0x80))
                Serial.printf("[zoom] camera reply=%02x\n",f[11]);
            i += len-1;
        }
    }
    return found;
}

static void updateLed();
static bool pump(unsigned duration, uint8_t expected = 0xff) {
    bool found = false;
    uint32_t start = millis();
    while (millis() - start < duration) {
        feedLoopWDT();
        found |= receive(expected);
        xbox.update();
        pocket_ble::update(false);
        updateLed();
        delay(3);
    }
    return found;
}

static const uint8_t presence[] = {0x17,0,0x46,0x23,0x7c,0x41,0x50,0x50,0,0,0,0,0,2};
static void heartbeat() {
    const uint8_t probe[] = {1,4,5};
    command(4,0x50,4,0x40,probe,sizeof(probe));
}

// Recovery state. A session that failed after association is not reused:
// the next attempt tears the station down so the AP sees a clean deauth
// and the driver is not still auto-reconnecting when we set the config.
static bool reassociate;
static bool useRandomMac;
static uint8_t failedAttempts;
// What the last failed attempt saw: the camera AP was not on the air,
// or Wi-Fi joined but the camera did not answer yet (it is still booting).
static bool lastApMissing, lastReachedCamera;
static uint32_t wakeRequestedAt;

static void requestWake(const char *why) {
    uint32_t now=millis();
    if (wakeRequestedAt && now-wakeRequestedAt<10000) return;
    wakeRequestedAt=now;
    // The BLE link re-sends the AP wake; a Mac running provision.mjs
    // also watches for this line.
    Serial.printf("[wake] request reason=%s\n",why);
    pocket_ble::wake();
}

static void shutdownWiFi() {
    udp.stop();
    WiFi.setAutoReconnect(false);
    if (WiFi.status()==WL_CONNECTED) {
        WiFi.disconnect(false,false);   // sends a deauth to the camera AP
        pump(200);
    }
    WiFi.mode(WIFI_OFF);
    pump(300);
}

static void applyStationMac() {
    uint8_t mac[6];
    if (useRandomMac) {
        uint32_t a=esp_random(), b=esp_random();
        mac[0]=0x02; mac[1]=a; mac[2]=a>>8; mac[3]=a>>16; mac[4]=b; mac[5]=b>>8;
    } else {
        esp_read_mac(mac,ESP_MAC_WIFI_STA);
    }
    esp_wifi_set_mac(WIFI_IF_STA,mac);
}

static bool cameraVisible(const String &name) {
    int count=WiFi.scanNetworks(false,true,false,120);
    bool found=false;
    for (int i=0;i<count && !found;++i) found=WiFi.SSID(i)==name;
    WiFi.scanDelete();
    return found;
}

static bool associate(const String &ssid, const String &password) {
    if (reassociate || WiFi.status()!=WL_CONNECTED) {
        shutdownWiFi();
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(false);
        applyStationMac();
        disconnectReason=0;
        WiFi.begin(ssid.c_str(), password.c_str());
        reassociate=false;
    }
    for (int i=0; i<60 && WiFi.status()!=WL_CONNECTED; ++i) {
        pump(250);
        // The driver gives up without auto-reconnect; retry without waiting
        // out the full window, but not faster than once a second.
        if (disconnectReason && WiFi.status()!=WL_CONNECTED && i%4==3) {
            if (disconnectReason==WIFI_REASON_ASSOC_COMEBACK_TIME_TOO_LONG) break;
            WiFi.begin(ssid.c_str(), password.c_str());
        }
    }
    if (WiFi.status()==WL_CONNECTED) return true;
    uint8_t reason=disconnectReason;
    reassociate=true;
    // A scan is refused while the station is still connecting.
    WiFi.disconnect(false,false);
    pump(100);
    bool visible=cameraVisible(ssid);
    Serial.printf("[camera] Wi-Fi association failed reason=%u ap=%s mac=%s\n",
        reason,visible ? "visible" : "not-found",useRandomMac ? "random" : "factory");
    if (reason==WIFI_REASON_ASSOC_COMEBACK_TIME_TOO_LONG && !useRandomMac) {
        // The AP is still holding our previous association (PMF comeback).
        // A new locally administered address is treated as a new client.
        useRandomMac=true;
        Serial.println("[camera] AP holds the old association; next attempt uses a random MAC");
    }
    lastApMissing=!visible;
    if (!visible) requestWake("ap-not-found");
    return false;
}

static bool connectCamera(const String &ssid, const String &password) {
    lastApMissing=lastReachedCamera=false;
    if (!associate(ssid,password)) return false;
    lastReachedCamera=true;
    Serial.printf("[camera] Wi-Fi associated rssi=%d\n",WiFi.RSSI());
    WiFiClient tcp;
    bool tcpOK = tcp.connect(camera,7001,1500);
    if (tcpOK) {
        // The reference sends the application pairing frame over the bootstrap socket.
        const char identifier[] = "001749319286102";
        uint8_t frame[13 + 1 + sizeof(identifier)-1 + 1 + 4] = {};
        frame[0]=0x55; frame[1]=sizeof(frame); frame[2]=4;
        frame[3]=crc(frame,3,0x77,0x8c);
        frame[4]=2; frame[5]=7; put(frame+6,0x8092);
        frame[8]=0x40; frame[9]=7; frame[10]=0x45;
        frame[11]=sizeof(identifier)-1;
        memcpy(frame+12,identifier,sizeof(identifier)-1);
        frame[11+sizeof(identifier)]=4;
        memcpy(frame+12+sizeof(identifier),"osmo",4);
        put(frame+sizeof(frame)-2,crc(frame,sizeof(frame)-2,0x3692,0x8408));
        tcp.write(frame,sizeof(frame));
        pump(150);
    }
    tcp.stop();
    Serial.printf("[camera] TCP 7001 %s\n", tcpOK ? "connected" : "unavailable");
    udp.stop();
    if (!udp.begin(0)) return false;
    seen2=seen3=false;
    memset(received,0,sizeof(received));
    session = 0x1000 + esp_random()%0xeffe;
    rx2 = rx3 = peerAck = lastTx = channel = 0x1000 + (esp_random()%0x1b00)*8;
    uint8_t hello[] = {0,0,0x64,0,0x64,0,0xc0,5,0x14,0,0,0x64,0,0,1,0x90,1,0xc0,5,0x14,0,0,0x64,0,0x14,0,0x64,0,0xc0,5,0x14,0,0,0x64,0,1,1,4,1,2};
    put(hello,channel);
    bool linked = false;
    for (int i=0; i<20 && !linked; ++i) {
        packet(0,0,hello,sizeof(hello));
        linked = pump(350,0);
    }
    if (!linked) { Serial.println("[camera] UDP handshake timed out"); return false; }
    Serial.println("[camera] UDP handshake OK");
    for (int i=0;i<5;++i) { pump(400); ack(); }
    sequence = channel + 8;
    peerAck = lastTx = channel;
    lastAckProgress=millis();
    uint8_t app[62] = {0,'A','P','P'};
    app[41]=2; app[50]=2; app[51]=8;
    command(0,0x81,0x48,0x80,app,sizeof(app)); pump(400); ack();
    command(0,0x88,0x28,0x40,presence,sizeof(presence)); pump(400); ack();
    const uint8_t init[] = {5,255,255,255,255};
    command(3,0xda,3,0x40,init,sizeof(init)); pump(400); ack();
    lastHeartbeat=0;
    for (int i=0; i<3 && !lastHeartbeat; ++i) {
        heartbeat();
        for(int j=0;j<8;++j) { pump(100); ack(); }
    }
    Serial.printf("[camera] rx types 0..5: %u %u %u %u %u %u, channel=%04x peerAck=%04x lastTx=%04x\n",
        received[0],received[1],received[2],received[3],received[4],received[5],channel,peerAck,lastTx);
    Serial.println(lastHeartbeat ? "[camera] gimbal heartbeat OK" : "[camera] gimbal heartbeat timed out");
    return lastHeartbeat != 0;
}

// Open-loop speed, as the camera itself handles zoom: each stage is an
// angular speed at 1x, and zooming in slows the gimbal by the camera's own
// factor (about a quarter at full zoom). Measured on this Pocket 3 at 1x:
// stick offset 100 -> 7.7 deg/s, 650 -> 56.5 deg/s, i.e. close to
// rate = kRate * (offset - kDeadband).
static constexpr float kRate=0.0887f, kDeadband=13.0f, kMaxOffset=650.0f;

static int stickOffset(float requested) {
    if (requested==0) return 0;
    float offset=constrain(kDeadband+fabsf(requested)/kRate,0.0f,kMaxOffset);
    return requested>0 ? lroundf(offset) : -lroundf(offset);
}

static int panOutput, tiltOutput;
static void joystick(float x, float y) {
    uint8_t payload[] = {0,4,0,0,0,4,0,0x80,0x22,0};
    tiltOutput=stickOffset(y*speedTargets[speedLevel]);
    panOutput=stickOffset(x*speedTargets[speedLevel]);
    put(payload,1024+tiltOutput);
    put(payload+4,1024+panOutput);
    command(4,1,4,0,payload,sizeof(payload));
}

static void zoom(int step) {
    uint8_t payload[] = {0xff,0,0,0};
    if (step) {
        payload[0]=1;
        payload[1]=0x47+abs(step);
        payload[2]=step>0;
    }
    command(2,0xb8,1,0x40,payload,sizeof(payload));
}

static void cameraButtons(const xbox_source::ControllerState &state, bool fresh, uint32_t now) {
    using namespace xbox_source::ButtonMask;
    constexpr uint16_t actions=B|Y|X;
    uint16_t buttons=fresh ? state.buttons & actions : 0;
    uint16_t pressed=buttons & ~priorButtons;
    priorButtons=buttons;
    if (!fresh) buttonsPrimed=false;
    if (fresh && !buttons) buttonsPrimed=true;
    while (int step=xbox.take_speed_step()) {
        if (!fresh) continue;
        int next=constrain(speedLevel+step,0,speedCount-1);
        Serial.printf("[speed] %s %d/%d target=%.1f deg/s%s\n",
            step>0?"RB":"LB",next+1,speedCount,speedTargets[next],
            next==speedLevel?" (limit)":"");
        speedLevel=next;
    }
    while (int step=xbox.take_dead_step()) {
        if (!fresh) continue;
        int next=constrain(tiltDeadLevel+step,0,tiltDeadCount-1);
        Serial.printf("[tilt] dead area %s (centre %.2f, full pan %.2f)%s\n",
            tiltDeadNames[next],tiltDeadLevels[next][0],tiltDeadLevels[next][0]+tiltDeadLevels[next][1],
            next==tiltDeadLevel?" (limit)":"");
        tiltDeadLevel=next;
    }
    if (buttonsPrimed && (pressed & (Y|X))) {
        bool selfie=!(pressed & Y);
        joystick(0,0);
        const uint8_t home[] = {0xfe,uint8_t(selfie ? 0x09 : 0x08)};
        command(4,0x4c,4,0x40,home,sizeof(home));
        centerStarted=now;
        armed=false;
        Serial.println(selfie ? "[selfie] X toggle requested" : "[home] Y requested");
    }
    if (recordPending && now-recordRequestedAt>3500) {
        recordPending=false;
        recordStatusAt=0;
        Serial.println("[record] state confirmation timed out");
    }
    if (buttonsPrimed && (pressed & B)) {
        if (recordPending || !recordStatusAt || now-recordStatusAt>2500 || (recordStatus & 0x40)) {
            Serial.println("[record] waiting for a settled camera state");
        } else {
            recordTarget=!(recordStatus & 0x80);
            uint8_t value=recordTarget;
            command(2,2,1,0x40,&value,1);
            recordPending=true;
            recordRequestedAt=now;
            Serial.printf("[record] requested %s\n",recordTarget ? "start" : "stop");
        }
    }
}

static bool updateZoom(const xbox_source::ControllerState &state, bool fresh, bool moving, uint32_t now) {
    float trigger=fresh ? state.right_trigger-state.left_trigger : 0;
    int step=fabsf(trigger)>0.12f ? (trigger>0 ? 1 : -1)*(1+int(fabsf(trigger)*2.0f)) : 0;
    // Stop immediately. Pace changes and repeats so a moving trigger cannot
    // burst commands next to the gimbal's periodic motion frame.
    if (step && lastZoom && (step>0)!=(lastZoom>0)) step=0;
    bool stop=step==0 && lastZoom!=0;
    uint32_t refresh = moving && step == lastZoom ? 400 : 150;
    bool sendActive=step!=0 && (lastZoom==0 || now-lastZoomAt>=refresh);
    if (stop || sendActive) {
        zoom(step);
        if (step!=lastZoom) Serial.printf("[zoom] %d\n",step);
        lastZoom=step;
        lastZoomAt=now;
        return true;
    }
    return false;
}

static String ssid, cameraPassword;
static uint32_t retryAt;
static bool haveName;
void setup() {
    Serial.begin(115200);
    Serial.setTimeout(100);
    // If the main loop stops making progress (for example the BLE stack
    // stalls after every device is power-cycled together), restart the
    // board instead of hanging. The longest normal blocking step is a
    // Wi-Fi association of about 15 s, which feeds the watchdog in pump().
    {
        esp_reset_reason_t why=esp_reset_reason();
        if (why==ESP_RST_TASK_WDT || why==ESP_RST_INT_WDT || why==ESP_RST_WDT)
            Serial.println("[boot] restarted by the watchdog after a stall");
        esp_task_wdt_config_t wdt={};
        wdt.timeout_ms=30000;
        wdt.idle_core_mask=0;
        wdt.trigger_panic=true;
        esp_task_wdt_reconfigure(&wdt);
        enableLoopWDT();
    }
    WiFi.persistent(false);
    WiFi.onEvent([](arduino_event_id_t event, arduino_event_info_t info) {
        if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED)
            disconnectReason = info.wifi_sta_disconnected.reason;
    });
    xbox_source::set_scan_observer(pocket_ble::onScanResult);
    xbox.init();
    pocket_ble::init();
    Serial.println("[camera] waiting for the Pocket 3 over BLE (or USB configuration)");
}

static bool motionActive;
static uint32_t ledFlashUntil;

// Status on the board's RGB LED (WS2812 on GPIO48, RGB_BUILTIN):
//   blue, slow blink    looking for / connecting to the Pocket 3 over BLE
//   blue, fast blink    approve the pairing on the Pocket 3 screen
//   yellow, blink       BLE ready, connecting the camera's Wi-Fi
//   purple, blink       camera ready, no Xbox controller connected
//   green               ready to operate
//   red                 camera is recording
//   white flash         View+Menu camera switch accepted
static void updateLed() {
    static uint32_t lastAt;
    static uint32_t shown=0xffffffff;
    uint32_t now=millis();
    if (now-lastAt<40) return;
    lastAt=now;
    bool slow=(now/500)&1, fast=(now/150)&1;
    uint32_t color;
    if (int32_t(ledFlashUntil-now)>0) color=0x303030;
    else if (!ready) {
        if (pocket_ble::awaitingApproval()) color=fast ? 0x000030 : 0;
        else if (!pocket_ble::connected() && !cameraPassword.length()) color=slow ? 0x000030 : 0;
        else color=slow ? 0x302000 : 0;
    } else if (!xbox.is_connected()) color=slow ? 0x200030 : 0;
    else if (recordStatusAt && (recordStatus & 0x80)) color=0x300000;
    else color=0x003000;
    if (color==shown) return;
    shown=color;
    rgbLedWrite(RGB_BUILTIN,(color>>16)&0xff,(color>>8)&0xff,color&0xff);
}

// Hold View + Menu for 3 s: forget the remembered Pocket 3, stop control and
// connect to whichever Pocket 3 is found next.
static void switchCamera() {
    ledFlashUntil=millis()+1000;
    if (ready) {
        joystick(0,0);
        if (lastZoom) zoom(0);
        lastZoom=0;
    }
    ready=armed=false;
    centerStarted=0;
    cameraPassword=String();
    ssid=String();
    haveName=false;
    reassociate=true;
    failedAttempts=0;
    retryAt=millis();
    shutdownWiFi();
    pocket_ble::forget();
}

static void checkForgetCombo() {
    using namespace xbox_source::ButtonMask;
    static uint32_t heldSince;
    static bool done;
    uint32_t eventAt;
    auto state=xbox.latest_state(&eventAt);
    bool held=xbox.is_connected() && eventAt && (state.buttons & (VIEW|MENU))==(VIEW|MENU);
    if (!held) { heldSince=0; done=false; return; }
    uint32_t now=millis();
    if (!heldSince) heldSince=now|1;
    if (done || now-heldSince<3000) return;
    done=true;
    Serial.println("[camera] View+Menu held: switching to another Pocket 3");
    switchCamera();
}

void loop() {
    xbox.update();
    pocket_ble::update(!ready || !motionActive);
    checkForgetCombo();
    updateLed();
    {
        String bleSsid, blePassword;
        if (pocket_ble::takeCredentials(bleSsid,blePassword)) {
            // Kept in RAM only; never printed.
            bool changed=bleSsid!=ssid || blePassword!=cameraPassword;
            ssid=bleSsid;
            cameraPassword=blePassword;
            haveName=false;
            if (!ready && changed) retryAt=millis();
        }
    }
    if (Serial.available()) {
        String line = Serial.readStringUntil('\n');
        if (line.endsWith("\r")) line.remove(line.length()-1);
        // Test hook: the same as holding View+Menu.
        if (line=="!switch") {
            Serial.println("[camera] switch requested over USB");
            switchCamera();
        } else if (ready) {
        } else if (!haveName) { ssid = line; haveName = true; }
        else {
            haveName = false;
            cameraPassword=line;
            retryAt=millis();
        }
    }
    if (!ready) {
        while (xbox.take_speed_step()) {}
        while (xbox.take_dead_step()) {}
        if (cameraPassword.length() && int32_t(millis()-retryAt)>=0) {
            recordStatusAt=poseAt=0;
            recordPending=buttonsPrimed=false;
            ready=connectCamera(ssid,cameraPassword);
            if (ready) {
                readyAt=millis();
                if (failedAttempts) Serial.printf("[camera] recovered after %u failed attempts\n",failedAttempts);
                failedAttempts=0;
            } else {
                udp.stop();
                reassociate=true;
                // Leave the radio idle while waiting, so the driver is not
                // still trying to connect when the next attempt starts.
                shutdownWiFi();
                if (failedAttempts<255) ++failedAttempts;
                if (lastApMissing && failedAttempts%3==0 && pocket_ble::connected()) {
                    // A fresh BLE session is what brings the camera AP back
                    // after a reboot; do the same here.
                    pocket_ble::reconnect();
                } else if (failedAttempts>=2) requestWake("session-failed");
                // Back off after repeated failures so the AP can drop stale state.
                // A camera that answers on Wi-Fi but not yet on the gimbal
                // channel is usually still starting up: keep retrying briskly.
                uint32_t wait=lastReachedCamera && failedAttempts<12 ? 2500
                    : failedAttempts<3 ? 2500 : failedAttempts<6 ? 8000 : 20000;
                Serial.printf("[camera] retry %u in %lu ms\n",failedAttempts,(unsigned long)wait);
                retryAt=millis()+wait;
            }
        }
        delay(5);
        return;
    }
    unsigned before=received[1]+received[2]+received[3];
    receive(0xff);
    uint32_t now = millis();
    static uint32_t lastProbe, lastAck, lastStick;
    static bool wasMoving;
    static uint32_t refreshStickAt;
    if (now - lastProbe >= 1000) {
        lastProbe = now;
        command(0,0x88,0x28,0x40,presence,sizeof(presence));
        heartbeat();
    }
    bool receivedTraffic=before != received[1]+received[2]+received[3];
    if (now-lastAck>=250 || (receivedTraffic && now-lastAck>=12)) {
        lastAck=now;
        ack();
    }
    bool wifiLost=WiFi.status()!=WL_CONNECTED;
    bool datalinkSilent=now-lastPacketAt>3000;
    bool commandsUnacknowledged=now-lastAckProgress>3500 && now-lastHeartbeat>3500;
    bool linkLost=wifiLost || datalinkSilent || commandsUnacknowledged;
    static uint32_t lastHealth;
    if (now-lastHealth>=5000 || linkLost) {
        lastHealth=now;
        Serial.printf("[health] up=%lu wifi=%d reason=%u rssi=%d udpAge=%lu heartbeatAge=%lu ackAge=%lu lag=%u rx=%u/%u/%u\n",
            (unsigned long)(now-readyAt),WiFi.status(),disconnectReason,WiFi.RSSI(),
            (unsigned long)(now-lastPacketAt),(unsigned long)(now-lastHeartbeat),(unsigned long)(now-lastAckProgress),
            uint16_t(lastTx-peerAck)/8,received[1],received[2],received[3]);
    }
    if (linkLost) {
        joystick(0,0);
        if (lastZoom) zoom(0);
        lastZoom=0;
        ready=armed=wasMoving=false;
        refreshStickAt=0;
        centerStarted=0;
        // Drop the association now: a silent AP-side session is not reused.
        reassociate=true;
        shutdownWiFi();
        retryAt=millis()+1500;
        Serial.printf("[camera] control stopped; reconnecting (wifi=%d udp=%d ack=%d)\n",
                      wifiLost,datalinkSilent,commandsUnacknowledged);
        return;
    }
    if (now-lastStick >= 50 || (refreshStickAt && int32_t(now-refreshStickAt)>=0)) {
        refreshStickAt=0;
        lastStick=now;
        uint32_t eventAt;
        auto state=xbox.latest_state(&eventAt);
        now=millis();
        bool connected=xbox.is_connected() && eventAt != 0;
        float x=connected && fabsf(state.left_stick_x)>0.15f ? state.left_stick_x : 0;
        // Outside the tilt dead area tilt ramps from zero (no jump at the edge).
        float tiltDead=tiltDeadLevels[tiltDeadLevel][0]+tiltDeadLevels[tiltDeadLevel][1]*fabsf(x);
        float rawY=connected ? -state.left_stick_y : 0;
        float y=fabsf(rawY)>tiltDead ? copysignf((fabsf(rawY)-tiltDead)/(1.0f-tiltDead),rawY) : 0;
        bool fresh = connected;
        cameraButtons(state, fresh, now);
        if (!fresh) armed=false;
        // Holding the Xbox button is how the controller is switched off, and
        // the link only drops seconds later. Stop at the press, and stay
        // stopped until the button is released and the stick is centred.
        static bool guideHeld;
        bool guide=fresh && (state.buttons & xbox_source::ButtonMask::XBOX);
        if (guide) armed=false;
        if (guide!=guideHeld) {
            guideHeld=guide;
            if (guide) Serial.println("[stick] Xbox button: motion stopped");
        }
        if (centerStarted) {
            wasMoving=false;
            if (now-centerStarted >= 1800 && x==0 && y==0) centerStarted=0;
        }
        if (!centerStarted && fresh && !guide && x==0 && y==0) armed=true;
        bool moving = armed && fresh && (x != 0 || y != 0);
        // A single zero frame can be lost on UDP, and the gimbal keeps the
        // last joystick speed until told otherwise. After motion stops,
        // repeat the zero frame for a while; with no controller connected,
        // keep sending it once a second.
        static uint32_t stopRepeatUntil, lastIdleStop;
        static uint32_t stopCheckAt;
        static int16_t stopYaw, stopPitch;
        if (wasMoving && !moving) {
            stopRepeatUntil=now+800;
            stopCheckAt=now+1500;
            stopYaw=yawAngle;
            stopPitch=pitchAngle;
        }
        if (moving) {
            joystick(x,y);
            stopCheckAt=0;
        } else if (centerStarted) {
            // Y/X recentre is running: zero joystick frames could cancel it.
            stopRepeatUntil=0;
        } else if (int32_t(stopRepeatUntil-now)>0 || wasMoving) {
            joystick(0,0);
        } else if (!connected && now-lastIdleStop>=1000) {
            lastIdleStop=now;
            joystick(0,0);
        }
        if (stopCheckAt && int32_t(now-stopCheckAt)>=0) {
            stopCheckAt=0;
            int dy=yawAngle-stopYaw;
            if (dy>1800) dy-=3600;
            if (dy<-1800) dy+=3600;
            Serial.printf("[stop] 1.5s after stop: yaw %+.1f deg, pitch %+.1f deg, poseAge=%lu\n",
                dy/10.0f,(pitchAngle-stopPitch)/10.0f,(unsigned long)(now-poseAt));
        }
        static uint32_t lastMotionLog;
        if (moving && now-lastMotionLog>=200) {
            lastMotionLog=now;
            Serial.printf("[motion] %lu x=%+.2f y=%+.2f stage=%d pose=%lu pitch=%d yaw=%d zoom=%d out=%d/%d\n",
                (unsigned long)now,x,y,speedLevel+1,(unsigned long)poseAt,pitchAngle,yawAngle,lastZoom,
                panOutput,tiltOutput);
        }
        if (wasMoving && !moving && !fresh) {
            Serial.printf("[stick] input stopped; connected=%d eventAge=%lu\n",
                connected,(unsigned long)(now-eventAt));
        }
        if (moving != wasMoving) {
            Serial.printf("[stick] %s x=%+.2f y=%+.2f\n", moving ? "moving" : "neutral", x, y);
            wasMoving = moving;
            motionActive = moving;
        }
    }
    // Run zoom between joystick slots when both controls are active.
    uint32_t zoomNow=millis();
    if (!refreshStickAt && zoomNow-lastStick>=18) {
        uint32_t zoomEventAt;
        auto state=xbox.latest_state(&zoomEventAt);
        zoomNow=millis();
        bool fresh=xbox.is_connected() && zoomEventAt;
        if (updateZoom(state,fresh,wasMoving,zoomNow) && wasMoving)
            refreshStickAt=millis()+8;
    }
    delay(3);
}
