#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <BLE.h>
#include <DHT.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>

#include "secrets.h"

// Wiring:
//   RGB LED        GPIO0 = blue, GPIO1 = green, GPIO2 = red
//   DHT11          GPIO3 = data
//   Touch button   GPIO4 = HIGH when pressed
//   OLED JMD0.96D-1 (SSD1306 I2C): SDA = GPIO9, SCL = GPIO8
//   If the module is wired the other way, firmware retries swapped pins.
//   DAC output     GPIO10 -> 1 kOhm -> connector, 100 nF from connector to GND
static constexpr int kPinBlue = 0;
static constexpr int kPinGreen = 1;
static constexpr int kPinRed = 2;
static constexpr int kDhtPin = 3;
static constexpr int kTouchPin = 4;
static constexpr int kOledSda = 9;
static constexpr int kOledScl = 8;
static constexpr int kDacPin = 10;
static constexpr bool kRgbCommonAnode = false;  // set true if the LED common pin is 3V3

static constexpr int kOledWidth = 128;
static constexpr int kOledHeight = 64;
static constexpr uint32_t kDacSampleHz = 20000;
static constexpr uint32_t kDacPwmHz = 80000;
static constexpr uint8_t kDacPwmBits = 8;
static constexpr uint32_t kTouchDebounceMs = 40;

static constexpr uint32_t kSampleIntervalMs = 2000;
static constexpr const char *kDeviceName = "ESP32-C3-BT";

static const BLEUUID kServiceUuid("7e0c0001-6b4a-4f1d-9c2e-1a2b3c4d5e6f");
static const BLEUUID kStatusUuid("7e0c0002-6b4a-4f1d-9c2e-1a2b3c4d5e6f");

static DHT dht(kDhtPin, DHT11);
static WebServer server(80);
static BLEServer bleServer;
static BLECharacteristic statusChr;
static Adafruit_SSD1306 display(kOledWidth, kOledHeight, &Wire, -1);

enum WaveShape : uint8_t { kWaveSine = 0, kWaveSaw = 1, kWaveTriangle = 2 };

struct WaveMode {
  WaveShape shape;
  uint16_t freqHz;
  const char *name;
};

static const WaveMode kWaveModes[] = {
    {kWaveSine, 20, "SINE"},     {kWaveSine, 50, "SINE"},     {kWaveSine, 100, "SINE"},
    {kWaveSaw, 20, "SAW"},       {kWaveSaw, 50, "SAW"},       {kWaveSaw, 100, "SAW"},
    {kWaveTriangle, 20, "TRI"},  {kWaveTriangle, 50, "TRI"},  {kWaveTriangle, 100, "TRI"},
};
static constexpr uint8_t kWaveModeCount = sizeof(kWaveModes) / sizeof(kWaveModes[0]);

static bool sensorOk = false;
static float humidity = NAN;
static float temperatureC = NAN;
static bool manualLed = false;
static uint8_t ledR = 0;
static uint8_t ledG = 0;
static uint8_t ledB = 0;
static uint32_t lastSampleMs = 0;
static bool displayOk = false;
static uint8_t oledAddr = 0x3C;
static uint8_t waveModeIndex = 0;
static bool touchStable = false;
static bool lastTouchRaw = false;
static uint32_t lastTouchChangeMs = 0;

static uint8_t sineTable[256];
static hw_timer_t *dacTimer = nullptr;
static volatile uint32_t dacPhase = 0;
static volatile uint32_t dacPhaseInc = 0;
static volatile uint8_t dacShape = kWaveSine;

static uint8_t pwmDuty(uint8_t value) {
  return kRgbCommonAnode ? static_cast<uint8_t>(255 - value) : value;
}

static void applyRgb(uint8_t r, uint8_t g, uint8_t b) {
  ledR = r;
  ledG = g;
  ledB = b;
  analogWrite(kPinRed, pwmDuty(r));
  analogWrite(kPinGreen, pwmDuty(g));
  analogWrite(kPinBlue, pwmDuty(b));
}

static void hsvToRgb(float h, float s, float v, uint8_t &r, uint8_t &g, uint8_t &b) {
  h = fmodf(h, 360.0f);
  if (h < 0) {
    h += 360.0f;
  }

  const float c = v * s;
  const float x = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
  const float m = v - c;
  float rp = 0, gp = 0, bp = 0;

  if (h < 60) {
    rp = c;
    gp = x;
  } else if (h < 120) {
    rp = x;
    gp = c;
  } else if (h < 180) {
    gp = c;
    bp = x;
  } else if (h < 240) {
    gp = x;
    bp = c;
  } else if (h < 300) {
    rp = x;
    bp = c;
  } else {
    rp = c;
    bp = x;
  }

  r = static_cast<uint8_t>((rp + m) * 255.0f + 0.5f);
  g = static_cast<uint8_t>((gp + m) * 255.0f + 0.5f);
  b = static_cast<uint8_t>((bp + m) * 255.0f + 0.5f);
}

static void applyHumidityColor() {
  if (!sensorOk) {
    applyRgb(40, 40, 40);
    return;
  }

  // Dry -> red, comfortable -> green, humid -> blue.
  const float hue = constrain(humidity, 0.0f, 100.0f) * 2.4f;
  uint8_t r = 0, g = 0, b = 0;
  hsvToRgb(hue, 1.0f, 0.75f, r, g, b);
  applyRgb(r, g, b);
}

static bool readSensor() {
  const float h = dht.readHumidity();
  const float t = dht.readTemperature();
  if (isnan(h) || isnan(t)) {
    sensorOk = false;
    return false;
  }

  humidity = h;
  temperatureC = t;
  sensorOk = true;
  return true;
}

static String jsonNumber(float value, uint8_t digits) {
  if (isnan(value)) {
    return "null";
  }
  return String(value, static_cast<unsigned int>(digits));
}

static String buildTelemetryJson() {
  String json;
  json.reserve(192);
  json += '{';
  json += "\"humidity\":";
  json += sensorOk ? jsonNumber(humidity, 1) : "null";
  json += ",\"tempC\":";
  json += sensorOk ? jsonNumber(temperatureC, 1) : "null";
  json += ",\"sensorOk\":";
  json += sensorOk ? "true" : "false";
  json += ",\"manualLed\":";
  json += manualLed ? "true" : "false";
  json += ",\"r\":";
  json += ledR;
  json += ",\"g\":";
  json += ledG;
  json += ",\"b\":";
  json += ledB;
  json += ",\"wifiConnected\":";
  json += (WiFi.status() == WL_CONNECTED) ? "true" : "false";
  json += ",\"ip\":\"";
  json += WiFi.localIP().toString();
  json += "\",\"wave\":\"";
  json += kWaveModes[waveModeIndex].name;
  json += "\",\"waveHz\":";
  json += kWaveModes[waveModeIndex].freqHz;
  json += "}";
  return json;
}

static uint8_t IRAM_ATTR waveformSample(uint8_t shape, uint32_t phase) {
  const uint8_t x = static_cast<uint8_t>(phase >> 24);
  if (shape == kWaveSaw) {
    return x;
  }
  if (shape == kWaveTriangle) {
    return (x < 128) ? static_cast<uint8_t>(x * 2) : static_cast<uint8_t>((255 - x) * 2);
  }
  return sineTable[x];
}

static void ARDUINO_ISR_ATTR onDacTimer() {
  dacPhase += dacPhaseInc;
  const uint8_t sample = waveformSample(dacShape, dacPhase);
  ledcWrite(kDacPin, sample);
}

static void applyWaveMode(uint8_t index) {
  waveModeIndex = index % kWaveModeCount;
  const WaveMode &mode = kWaveModes[waveModeIndex];
  dacShape = mode.shape;
  dacPhaseInc = static_cast<uint32_t>((static_cast<uint64_t>(mode.freqHz) << 32) / kDacSampleHz);
  dacPhase = 0;
}

static void nextWaveMode() {
  applyWaveMode(waveModeIndex + 1);
}

static bool readTouchRaw() {
  return digitalRead(kTouchPin) == HIGH;
}

static bool touchPressedEvent() {
  const bool raw = readTouchRaw();
  if (raw != lastTouchRaw) {
    lastTouchRaw = raw;
    lastTouchChangeMs = millis();
  }
  if ((millis() - lastTouchChangeMs) < kTouchDebounceMs) {
    return false;
  }
  if (raw && !touchStable) {
    touchStable = true;
    return true;
  }
  if (!raw && touchStable) {
    touchStable = false;
  }
  return false;
}

static void updateDisplay() {
  if (!displayOk) {
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("DHT11 sensor");

  display.setTextSize(2);
  display.setCursor(0, 16);
  if (sensorOk) {
    display.printf("%.1f C", temperatureC);
  } else {
    display.print("--.- C");
  }

  display.setCursor(0, 36);
  if (sensorOk) {
    display.printf("%.1f %%", humidity);
  } else {
    display.print("--.- %");
  }

  display.setTextSize(1);
  display.setCursor(0, 56);
  display.printf("%s %u Hz", kWaveModes[waveModeIndex].name, kWaveModes[waveModeIndex].freqHz);
  display.display();
}

static uint8_t scanOledAddress() {
  uint8_t found = 0;
  Serial.print("I2C scan:");
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", addr);
      if (addr == 0x3C || addr == 0x3D) {
        found = addr;
      }
    }
  }
  if (!found) {
    Serial.print(" none");
  }
  Serial.println();
  return found;
}

static bool tryStartDisplay(int sda, int scl) {
  Wire.end();
  Wire.begin(sda, scl);
  Wire.setClock(100000);
  delay(50);

  const uint8_t addr = scanOledAddress();
  if (!addr) {
    return false;
  }
  if (!display.begin(SSD1306_SWITCHCAPVCC, addr)) {
    Serial.printf("SSD1306 begin failed at 0x%02X\n", addr);
    return false;
  }

  oledAddr = addr;
  displayOk = true;
  display.clearDisplay();
  display.display();
  Serial.printf("OLED ready at I2C 0x%02X (SDA GPIO%d, SCL GPIO%d)\n", addr, sda, scl);
  return true;
}

static bool startDisplay() {
  if (tryStartDisplay(kOledSda, kOledScl)) {
    return true;
  }

  Serial.println("Retrying OLED with SDA/SCL swapped...");
  if (tryStartDisplay(kOledScl, kOledSda)) {
    return true;
  }

  Serial.println("OLED not found. Check VCC/GND and SDA/SCL on GPIO8/GPIO9.");
  return false;
}

static bool startDac() {
  for (int i = 0; i < 256; ++i) {
    const float s = sinf(2.0f * PI * static_cast<float>(i) / 256.0f);
    sineTable[i] = static_cast<uint8_t>(128.0f + 127.0f * s + 0.5f);
  }

  if (!ledcAttach(kDacPin, kDacPwmHz, kDacPwmBits)) {
    Serial.println("DAC PWM attach failed on GPIO10");
    return false;
  }
  ledcWrite(kDacPin, 0);

  dacTimer = timerBegin(1000000);
  if (!dacTimer) {
    Serial.println("DAC timer start failed");
    return false;
  }
  timerAttachInterrupt(dacTimer, &onDacTimer);
  timerAlarm(dacTimer, 1000000 / kDacSampleHz, true, 0);
  applyWaveMode(0);
  Serial.println("PWM DAC running on GPIO10. Use RC: 1 kOhm + 100 nF.");
  return true;
}

static void publishTelemetry() {
  const String json = buildTelemetryJson();
  Serial.println(json);

  if (statusChr) {
    statusChr.setValue(json);
    if (statusChr.getSubscribedCount() > 0) {
      statusChr.notify();
    }
  }
}

static bool requireAuth() {
  if (server.authenticate(AUTH_USER, AUTH_PASS)) {
    return true;
  }
  server.requestAuthentication(BASIC_AUTH, "ESP32-C3", "Login required");
  return false;
}

static const char kIndexHtml[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32-C3 Climate</title>
  <style>
    :root {
      --bg: #0f1419;
      --card: #1a2332;
      --text: #e7ecf3;
      --muted: #8b9bb4;
      --accent: #3d8bfd;
      --ok: #3dd68c;
      --border: #2a3648;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: "Segoe UI", system-ui, sans-serif;
      background: radial-gradient(1200px 600px at 10% -10%, #1b2a44, var(--bg));
      color: var(--text);
      min-height: 100vh;
    }
    main { max-width: 40rem; margin: 0 auto; padding: 1.25rem 1rem 2.5rem; }
    h1 { font-size: 1.35rem; margin: 0 0 0.25rem; }
    .sub { color: var(--muted); margin: 0 0 1.25rem; }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 0.85rem;
      padding: 1rem 1.1rem;
      margin-bottom: 0.9rem;
    }
    h2 {
      font-size: 0.85rem; text-transform: uppercase; letter-spacing: 0.06em;
      color: var(--muted); margin: 0 0 0.75rem;
    }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 0.75rem; }
    .metric label { display: block; color: var(--muted); font-size: 0.75rem; }
    .metric strong { font-size: 1.6rem; font-variant-numeric: tabular-nums; }
    .row { display: flex; gap: 0.65rem; flex-wrap: wrap; }
    button, .switch {
      border: 0; border-radius: 0.65rem; padding: 0.75rem 1rem;
      font-weight: 600; cursor: pointer;
    }
    button { background: #243044; color: var(--text); flex: 1; }
    button.active { background: var(--accent); color: #fff; }
    .preview {
      width: 2.4rem; height: 2.4rem; border-radius: 50%;
      border: 2px solid #fff3; box-shadow: 0 0 16px #0006;
    }
    .led-head { display: flex; align-items: center; justify-content: space-between; gap: 0.75rem; }
    #wheelWrap { display: flex; flex-direction: column; align-items: center; gap: 0.75rem; margin-top: 1rem; }
    canvas { width: min(260px, 80vw); height: auto; touch-action: none; cursor: crosshair; }
    .disabled { opacity: 0.45; pointer-events: none; }
    footer { color: var(--muted); font-size: 0.8rem; }
    @media (max-width: 420px) { .grid { grid-template-columns: 1fr; } }
  </style>
</head>
<body>
  <main>
    <h1>ESP32-C3 climate</h1>
    <p class="sub">DHT11 humidity and temperature, RGB LED by humidity or manual color.</p>

    <section class="card">
      <h2>Sensor</h2>
      <div class="grid">
        <div class="metric"><label>Humidity</label><strong id="humidity">…</strong></div>
        <div class="metric"><label>Temperature</label><strong id="temp">…</strong></div>
      </div>
    </section>

    <section class="card">
      <div class="led-head">
        <h2>RGB LED</h2>
        <div id="preview" class="preview"></div>
      </div>
      <div class="row">
        <button id="autoBtn" type="button">Humidity color</button>
        <button id="manualBtn" type="button">Manual color</button>
      </div>
      <div id="wheelWrap" class="disabled">
        <canvas id="wheel" width="260" height="260"></canvas>
        <div id="rgbText">R 0 · G 0 · B 0</div>
      </div>
    </section>

    <footer>Updated <span id="updated">—</span> · <span id="ip">no Wi-Fi</span></footer>
  </main>
  <script>
    const $ = (id) => document.getElementById(id);
    const canvas = $('wheel');
    const ctx = canvas.getContext('2d');
    let manual = false;
    let dragging = false;
    let lastSent = 0;

    function drawWheel() {
      const w = canvas.width, h = canvas.height;
      const cx = w / 2, cy = h / 2, radius = w / 2 - 4;
      const img = ctx.createImageData(w, h);
      for (let y = 0; y < h; y++) {
        for (let x = 0; x < w; x++) {
          const dx = x - cx, dy = y - cy;
          const dist = Math.sqrt(dx * dx + dy * dy);
          const i = (y * w + x) * 4;
          if (dist > radius) { img.data[i + 3] = 0; continue; }
          let hue = Math.atan2(dy, dx) * 180 / Math.PI;
          if (hue < 0) hue += 360;
          const sat = dist / radius;
          const rgb = hsvToRgb(hue, sat, 1);
          img.data[i] = rgb[0];
          img.data[i + 1] = rgb[1];
          img.data[i + 2] = rgb[2];
          img.data[i + 3] = 255;
        }
      }
      ctx.putImageData(img, 0, 0);
    }

    function hsvToRgb(h, s, v) {
      const c = v * s;
      const x = c * (1 - Math.abs((h / 60) % 2 - 1));
      const m = v - c;
      let r = 0, g = 0, b = 0;
      if (h < 60) { r = c; g = x; }
      else if (h < 120) { r = x; g = c; }
      else if (h < 180) { g = c; b = x; }
      else if (h < 240) { g = x; b = c; }
      else if (h < 300) { r = x; b = c; }
      else { r = c; b = x; }
      return [Math.round((r + m) * 255), Math.round((g + m) * 255), Math.round((b + m) * 255)];
    }

    function setPreview(r, g, b) {
      $('preview').style.background = `rgb(${r},${g},${b})`;
      $('rgbText').textContent = `R ${r} · G ${g} · B ${b}`;
    }

    function render(d) {
      $('humidity').textContent = d.humidity == null ? 'n/a' : d.humidity.toFixed(1) + ' %';
      $('temp').textContent = d.tempC == null ? 'n/a' : d.tempC.toFixed(1) + ' °C';
      $('ip').textContent = d.ip || 'no Wi-Fi';
      $('updated').textContent = new Date().toLocaleTimeString();
      manual = !!d.manualLed;
      $('autoBtn').classList.toggle('active', !manual);
      $('manualBtn').classList.toggle('active', manual);
      $('wheelWrap').classList.toggle('disabled', !manual);
      setPreview(d.r, d.g, d.b);
    }

    async function refresh() {
      const res = await fetch('/api/status');
      render(await res.json());
    }

    async function setMode(nextManual) {
      await fetch('/api/led?mode=' + (nextManual ? 'manual' : 'auto'));
      await refresh();
    }

    async function sendColor(r, g, b) {
      setPreview(r, g, b);
      await fetch(`/api/led?mode=manual&r=${r}&g=${g}&b=${b}`);
    }

    function pickColor(ev) {
      if (!manual) return;
      const rect = canvas.getBoundingClientRect();
      const x = (ev.clientX - rect.left) * (canvas.width / rect.width);
      const y = (ev.clientY - rect.top) * (canvas.height / rect.height);
      const cx = canvas.width / 2, cy = canvas.height / 2;
      const dx = x - cx, dy = y - cy;
      const radius = canvas.width / 2 - 4;
      const dist = Math.sqrt(dx * dx + dy * dy);
      if (dist > radius) return;
      let hue = Math.atan2(dy, dx) * 180 / Math.PI;
      if (hue < 0) hue += 360;
      const rgb = hsvToRgb(hue, dist / radius, 1);
      const now = Date.now();
      if (now - lastSent > 80 || ev.type === 'pointerup') {
        lastSent = now;
        sendColor(rgb[0], rgb[1], rgb[2]);
      } else {
        setPreview(rgb[0], rgb[1], rgb[2]);
      }
    }

    canvas.addEventListener('pointerdown', (ev) => {
      dragging = true;
      canvas.setPointerCapture(ev.pointerId);
      pickColor(ev);
    });
    canvas.addEventListener('pointermove', (ev) => { if (dragging) pickColor(ev); });
    canvas.addEventListener('pointerup', (ev) => { dragging = false; pickColor(ev); });

    $('autoBtn').onclick = () => setMode(false);
    $('manualBtn').onclick = () => setMode(true);
    drawWheel();
    refresh();
    setInterval(refresh, 2000);
  </script>
</body>
</html>
)HTML";

static void handleRoot() {
  if (!requireAuth()) {
    return;
  }
  server.send_P(200, "text/html; charset=utf-8", kIndexHtml);
}

static void handleStatus() {
  if (!requireAuth()) {
    return;
  }
  server.send(200, "application/json", buildTelemetryJson());
}

static uint8_t argByte(const char *name, uint8_t fallback) {
  if (!server.hasArg(name)) {
    return fallback;
  }
  const int value = server.arg(name).toInt();
  if (value < 0) {
    return 0;
  }
  if (value > 255) {
    return 255;
  }
  return static_cast<uint8_t>(value);
}

static void handleLed() {
  if (!requireAuth()) {
    return;
  }

  if (server.hasArg("mode")) {
    manualLed = server.arg("mode") == "manual";
  }

  if (manualLed) {
    if (server.hasArg("r") || server.hasArg("g") || server.hasArg("b")) {
      applyRgb(argByte("r", ledR), argByte("g", ledG), argByte("b", ledB));
    }
  } else {
    applyHumidityColor();
  }

  server.send(200, "application/json", buildTelemetryJson());
}

static void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

static void connectWiFi() {
  Serial.printf("Connecting to Wi-Fi SSID: %s\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  const uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print('.');
    if (millis() - start > 30000) {
      Serial.println("\nWi-Fi timeout. Edit include/secrets.h and re-upload.");
      return;
    }
  }

  Serial.println();
  Serial.print("Wi-Fi connected. Open http://");
  Serial.println(WiFi.localIP());
}

static bool startBluetooth() {
  Serial.printf("Starting Bluetooth as \"%s\"...\n", kDeviceName);

  BTStatus status = BLE.begin(kDeviceName);
  if (!status) {
    Serial.printf("Bluetooth start failed: %s\n", status.toString());
    return false;
  }

  bleServer = BLE.createServer();
  if (!bleServer) {
    Serial.println("BLE server create failed");
    return false;
  }

  bleServer.onConnect([](BLEServer, const BLEConnInfo &conn) {
    Serial.printf("BLE client connected: %s\n", conn.getAddress().toString().c_str());
  });
  bleServer.onDisconnect([](BLEServer server, const BLEConnInfo &conn, uint8_t reason) {
    Serial.printf("BLE client disconnected: %s (reason 0x%02X)\n",
                  conn.getAddress().toString().c_str(), reason);
    server.startAdvertising();
  });
  bleServer.advertiseOnDisconnect(true);

  BLEService service = bleServer.createService(kServiceUuid);
  if (!service) {
    Serial.println("BLE service create failed");
    return false;
  }

  statusChr = service.createCharacteristic(
      kStatusUuid, BLEProperty::Read | BLEProperty::Notify, BLEPermission::ReadOpen);
  if (!statusChr) {
    Serial.println("BLE characteristic create failed");
    return false;
  }

  statusChr.setDescription("DHT11 humidity and temperature");
  statusChr.setValue(buildTelemetryJson());

  status = bleServer.start();
  if (!status) {
    Serial.printf("BLE server start failed: %s\n", status.toString());
    return false;
  }

  BLEAdvertising advertising = BLE.getAdvertising();
  advertising.setName(kDeviceName);
  advertising.addServiceUUID(kServiceUuid);
  status = advertising.start();
  if (!status) {
    Serial.printf("BLE advertising failed: %s\n", status.toString());
    return false;
  }

  Serial.println("Bluetooth advertising as ESP32-C3-BT");
  return true;
}

static void sampleAndPublish() {
  readSensor();
  if (!manualLed) {
    applyHumidityColor();
  }
  publishTelemetry();
  updateDisplay();
}

void setup() {
  pinMode(kPinRed, OUTPUT);
  pinMode(kPinGreen, OUTPUT);
  pinMode(kPinBlue, OUTPUT);
  applyRgb(0, 0, 0);

  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("ESP32-C3 Super Mini — DHT11 + RGB + OLED + DAC");
  Serial.println("RGB: GPIO0/1/2. DHT11: GPIO3. Touch: GPIO4. OLED SDA/SCL: GPIO9/8. DAC: GPIO10.");

  pinMode(kTouchPin, INPUT_PULLDOWN);
  lastTouchRaw = readTouchRaw();
  touchStable = lastTouchRaw;
  lastTouchChangeMs = millis();

  dht.begin();
  delay(1500);  // DHT11 needs time after power-up
  dht.readHumidity();
  dht.readTemperature();
  delay(2000);  // discard the first unstable DHT11 sample

  startDisplay();
  startDac();
  readSensor();
  updateDisplay();

  connectWiFi();
  if (!startBluetooth()) {
    Serial.println("Bluetooth did not start. Continuing with USB serial and Wi-Fi.");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/led", HTTP_GET, handleLed);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("HTTP server started on port 80");

  sampleAndPublish();
  lastSampleMs = millis();
}

void loop() {
  server.handleClient();

  if (touchPressedEvent()) {
    nextWaveMode();
    readSensor();
    updateDisplay();
    Serial.printf("Touch: %s %u Hz, T=%.1f C, H=%.1f %%\n", kWaveModes[waveModeIndex].name,
                  kWaveModes[waveModeIndex].freqHz, temperatureC, humidity);
  }

  if ((millis() - lastSampleMs) >= kSampleIntervalMs) {
    lastSampleMs = millis();
    sampleAndPublish();
  }

  static uint32_t lastWifiTryMs = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastWifiTryMs > 5000) {
    lastWifiTryMs = millis();
    Serial.println("Wi-Fi lost, reconnecting...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}
