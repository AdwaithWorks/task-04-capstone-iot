/*
 * Resilient Telemetry Node with Power-Budget Mode
 * ESP32 DevKit C v4 + MPU6050 (I2C 21/22) + red LED (GPIO 18, 220 ohm)
 *
 * loop()  (core 1): 50 ms timer tick -> tilt sampling, power mode, LED, enqueue
 * netTask (core 0): Wi-Fi / MQTT reconnects and publishing
 *
 * PubSubClient::connect() blocks while it waits for the broker, so all network
 * code runs in its own task. A slow broker therefore never stalls sampling.
 *
 * Serial commands (115200 baud): 'o' = force offline, 'n' = restore network.
 */
#include <WiFi.h>
#include <Wire.h>
#include <PubSubClient.h>

// ===================== CONFIGURATION (no secrets here) =====================
const char*    WIFI_SSID     = "Wokwi-GUEST";   // Wokwi's open simulated AP
const char*    WIFI_PASSWORD = "";              // Keep empty in the public repo
const int      WIFI_CHANNEL  = 6;               // Wokwi AP channel; use 0 on real hardware
const char*    MQTT_HOST     = "broker.hivemq.com";
const uint16_t MQTT_PORT     = 1883;
const char*    MQTT_TOPIC    = "adwaithworks/esp32/task04/telemetry";

// ============================== HARDWARE ===================================
const int     PIN_SDA  = 21;
const int     PIN_SCL  = 22;
const int     PIN_LED  = 18;
const uint8_t MPU_ADDR = 0x68;

// ================================ TIMING ===================================
const uint32_t TICK_US          = 50000;  // hardware timer period (50 ms)
const uint8_t  SAMPLE_TICKS     = 2;      // 100 ms tilt check, in both modes
const uint8_t  ACTIVE_PUB_TICKS = 4;      // 200 ms telemetry
const uint8_t  ECO_PUB_TICKS    = 20;     // 1000 ms telemetry
const float    TILT_ALERT_DEG   = 25.0f;
const uint32_t STABLE_HOLD_MS   = 5000;
const uint32_t WIFI_RETRY_MS    = 3000;
const uint32_t MQTT_RETRY_MS    = 2000;
const uint32_t FLUSH_GAP_MS     = 50;     // pace the backlog (max ~20 msg/s)

// ============================== RING BUFFER ================================
const uint8_t BUF_SIZE = 50;

struct Record {
  uint32_t seq;
  uint32_t tsMs;
  uint32_t freeHeap;
  float    tiltDeg;
  bool     ledOn;
  bool     active;
  bool     buffered;   // true if it had to wait for the network
};

Record   ring[BUF_SIZE];
uint8_t  ringHead  = 0;   // oldest item
uint8_t  ringCount = 0;
uint32_t nextSeq   = 0;
uint32_t dropped   = 0;   // oldest records overwritten while full
portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool tickFlag     = false;
volatile bool netOnline    = false;
volatile bool forceOffline = false;

hw_timer_t*  tickTimer = nullptr;
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

void ringPush(Record r) {
  portENTER_CRITICAL(&ringMux);
  r.seq = nextSeq++;
  if (ringCount == BUF_SIZE) {               // full: overwrite the oldest
    ringHead = (ringHead + 1) % BUF_SIZE;
    ringCount--;
    dropped++;
  }
  ring[(ringHead + ringCount) % BUF_SIZE] = r;
  ringCount++;
  portEXIT_CRITICAL(&ringMux);
}

// Copy the oldest record without removing it. 'behind' = records queued after it.
bool ringPeek(Record& out, uint8_t& behind) {
  portENTER_CRITICAL(&ringMux);
  bool ok = ringCount > 0;
  if (ok) {
    out = ring[ringHead];
    behind = ringCount - 1;
  }
  portEXIT_CRITICAL(&ringMux);
  return ok;
}

// Remove the oldest record only if it is still the one that was just sent.
void ringPop(uint32_t seq) {
  portENTER_CRITICAL(&ringMux);
  if (ringCount > 0 && ring[ringHead].seq == seq) {
    ringHead = (ringHead + 1) % BUF_SIZE;
    ringCount--;
  }
  portEXIT_CRITICAL(&ringMux);
}

void ringMarkAllBuffered() {
  portENTER_CRITICAL(&ringMux);
  for (uint8_t i = 0; i < ringCount; i++) ring[(ringHead + i) % BUF_SIZE].buffered = true;
  portEXIT_CRITICAL(&ringMux);
}

// =============================== TIMER ISR =================================
void IRAM_ATTR onTick() { tickFlag = true; }

void startTickTimer() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  tickTimer = timerBegin(1000000);                       // 1 MHz time base
  timerAttachInterrupt(tickTimer, &onTick);
  timerAlarm(tickTimer, TICK_US, true, 0);
#else
  tickTimer = timerBegin(0, 80, true);                   // 80 MHz / 80 = 1 MHz
  timerAttachInterrupt(tickTimer, &onTick, true);
  timerAlarmWrite(tickTimer, TICK_US, true);
  timerAlarmEnable(tickTimer);
#endif
}

// ================================ MPU6050 ==================================
bool mpuWake() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);                 // PWR_MGMT_1
  Wire.write(0x00);                 // leave sleep mode
  return Wire.endTransmission() == 0;
}

// Tilt = angle between the measured gravity vector and the board's Z axis.
bool readTilt(float& tiltDeg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                 // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;

  int16_t raw[3];
  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    raw[i] = (int16_t)((hi << 8) | lo);
  }
  float x = raw[0], y = raw[1], z = raw[2];
  if (x == 0 && y == 0 && z == 0) return false;          // sensor asleep or faulty
  tiltDeg = atan2f(sqrtf(x * x + y * y), z) * 180.0f / PI;
  return true;
}

// ============================ NETWORK (core 0) =============================
void netTask(void*) {
  uint32_t lastWifiTry = 0, lastMqttTry = 0, lastSend = 0;
  bool wifiTried = false, mqttTried = false, wasOnline = false;

  char clientId[32];
  snprintf(clientId, sizeof(clientId), "task04-%08lx", (unsigned long)esp_random());

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);     // retries are timed below
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(384);
  mqtt.setKeepAlive(10);
  mqtt.setSocketTimeout(3);

  for (;;) {
    uint32_t now = millis();

    if (forceOffline) {
      if (mqtt.connected()) mqtt.disconnect();
      if (WiFi.status() == WL_CONNECTED) WiFi.disconnect();
    } else if (WiFi.status() != WL_CONNECTED) {
      if (!wifiTried || now - lastWifiTry >= WIFI_RETRY_MS) {
        wifiTried = true;
        lastWifiTry = now;
        Serial.println("[net] connecting Wi-Fi...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL);
      }
    } else if (!mqtt.connected()) {
      if (!mqttTried || now - lastMqttTry >= MQTT_RETRY_MS) {
        mqttTried = true;
        Serial.println("[net] connecting MQTT...");
        bool ok = mqtt.connect(clientId);
        lastMqttTry = millis();     // measured from the end of the attempt
        Serial.println(ok ? "[net] MQTT connected" : "[net] MQTT failed");
      }
    }

    bool online = !forceOffline && WiFi.status() == WL_CONNECTED && mqtt.connected();
    netOnline = online;
    if (wasOnline && !online) {
      ringMarkAllBuffered();
      Serial.println("[net] offline, buffering");
    }
    wasOnline = online;

    if (online) {
      mqtt.loop();
      Record r;
      uint8_t behind;
      if (millis() - lastSend >= FLUSH_GAP_MS && ringPeek(r, behind)) {
        char json[256];
        snprintf(json, sizeof(json),
                 "{\"ts_ms\":%lu,\"uptime_s\":%lu,\"free_heap\":%lu,\"tilt_deg\":%.1f,"
                 "\"led\":\"%s\",\"power_mode\":\"%s\",\"buf_count\":%u,\"buffered\":%s}",
                 (unsigned long)r.tsMs, (unsigned long)(r.tsMs / 1000),
                 (unsigned long)r.freeHeap, r.tiltDeg,
                 r.ledOn ? "ON" : "OFF", r.active ? "ACTIVE" : "ECO_BUDGET",
                 (unsigned)behind, r.buffered ? "true" : "false");
        if (mqtt.publish(MQTT_TOPIC, json)) {
          ringPop(r.seq);           // keep it queued unless the send succeeded
          Serial.println(json);
        }
        lastSend = millis();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));  // yield core 0 (this is not loop())
  }
}

// ========================= SAMPLING / POWER (core 1) =======================
float    tiltDeg       = 0.0f;
bool     sensorOk      = false;
bool     activeMode    = true;
uint32_t lastUnstable  = 0;
uint8_t  sampleTicks   = 0;
uint8_t  publishTicks  = 0;

bool isFlushing() {
  Record r;
  uint8_t behind;
  return netOnline && ringPeek(r, behind) && r.buffered;
}

// Returns true when the mode has just switched from ECO to ACTIVE.
bool updatePowerMode() {
  uint32_t now = millis();
  bool alert = !sensorOk || fabsf(tiltDeg) >= TILT_ALERT_DEG;   // fail safe
  if (alert) lastUnstable = now;

  bool wasActive = activeMode;
  // While offline the backlog does not force ACTIVE: staying at 1 Hz when
  // stable makes the 50 slots last 50 s instead of 10 s.
  activeMode = alert || isFlushing() || (now - lastUnstable <= STABLE_HOLD_MS);
  digitalWrite(PIN_LED, activeMode ? HIGH : LOW);
  return activeMode && !wasActive;
}

void enqueueReading() {
  Record r = {};
  r.tsMs     = millis();
  r.freeHeap = ESP.getFreeHeap();
  r.tiltDeg  = tiltDeg;
  r.ledOn    = activeMode;
  r.active   = activeMode;
  r.buffered = !netOnline || forceOffline;
  ringPush(r);
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'o') { forceOffline = true;  Serial.println("[test] forced OFFLINE"); }
    if (c == 'n') { forceOffline = false; Serial.println("[test] network restored"); }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(20);
  if (!mpuWake()) Serial.println("[mpu] not responding, check wiring");

  lastUnstable = millis();
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);
  startTickTimer();
  Serial.println("Ready. Type 'o' to go offline, 'n' to reconnect.");
}

void loop() {
  handleSerial();
  if (!tickFlag) return;
  tickFlag = false;

  bool wokeUp = false;
  if (++sampleTicks >= SAMPLE_TICKS) {
    sampleTicks = 0;
    float t;
    sensorOk = readTilt(t);
    if (sensorOk) tiltDeg = t;
    else mpuWake();
    wokeUp = updatePowerMode();
  }

  publishTicks++;
  uint8_t period = activeMode ? ACTIVE_PUB_TICKS : ECO_PUB_TICKS;
  if (wokeUp || publishTicks >= period) {   // an alert is sent immediately
    publishTicks = 0;
    if (sensorOk) enqueueReading();         // never report a stale tilt value
  }

  static uint32_t reportedDrops = 0;
  if (dropped - reportedDrops >= 10) {
    reportedDrops = dropped;
    Serial.printf("[buf] full: %lu oldest records overwritten\n", (unsigned long)dropped);
  }
}
```[cite: 10]
