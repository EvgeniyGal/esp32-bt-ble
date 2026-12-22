#include <Arduino.h>
#include <BLE.h>

// ESP32-C3 Super Mini: onboard LED is active-low on GPIO 8, BOOT button on GPIO 9.
static constexpr int kLedPin = 8;
static constexpr bool kLedActiveLow = true;
static constexpr int kButtonPin = 9;
static constexpr uint32_t kSendIntervalMs = 2000;
static constexpr uint32_t kDebounceMs = 30;

static constexpr const char *kDeviceName = "ESP32-C3-BT";

// Custom GATT service: one readable/notify characteristic with JSON telemetry.
// nRF Connect shows a Read arrow and a Notify icon on this characteristic.
static const BLEUUID kServiceUuid("7e0c0001-6b4a-4f1d-9c2e-1a2b3c4d5e6f");
static const BLEUUID kStatusUuid("7e0c0002-6b4a-4f1d-9c2e-1a2b3c4d5e6f");

static BLEServer bleServer;
static BLECharacteristic statusChr;

static bool buttonPressed = false;
static bool lastRawPressed = false;
static uint32_t lastDebounceMs = 0;
static uint32_t lastSendMs = 0;

static void applyLed(bool on) {
  digitalWrite(kLedPin, (on ^ kLedActiveLow) ? HIGH : LOW);
}

static bool readButtonRaw() {
  // BOOT / typical pull-up button: pressed = LOW.
  return digitalRead(kButtonPin) == LOW;
}

static void updateButton() {
  const bool raw = readButtonRaw();
  if (raw != lastRawPressed) {
    lastRawPressed = raw;
    lastDebounceMs = millis();
  }
  if ((millis() - lastDebounceMs) >= kDebounceMs) {
    buttonPressed = lastRawPressed;
  }
}

static float readChipTempC() {
  return temperatureRead();
}

static String buildTelemetryLine() {
  const float tempC = readChipTempC();

  String line;
  line.reserve(64);
  line += "{\"buttonPressed\":";
  line += buttonPressed ? "true" : "false";
  line += ",\"tempC\":";
  if (isnan(tempC)) {
    line += "null";
  } else {
    line += String(tempC, 1);
  }
  line += '}';
  return line;
}

static void publishTelemetry() {
  const String line = buildTelemetryLine();
  Serial.println(line);

  if (statusChr) {
    statusChr.setValue(line);
    if (statusChr.getSubscribedCount() > 0) {
      statusChr.notify();
    }
  }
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

  statusChr.setDescription("Button and temperature");
  statusChr.setValue(buildTelemetryLine());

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

  Serial.println("Bluetooth advertising.");
  Serial.println("In nRF Connect open the custom service, then Read or Notify on");
  Serial.println("characteristic \"Button and temperature\".");
  return true;
}

void setup() {
  pinMode(kLedPin, OUTPUT);
  applyLed(false);

  pinMode(kButtonPin, INPUT_PULLUP);
  lastRawPressed = readButtonRaw();
  buttonPressed = lastRawPressed;
  lastDebounceMs = millis();

  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("ESP32-C3 Super Mini — BLE button + temperature");
  Serial.println("Button: onboard BOOT (GPIO 9). Hold is pressed, release is idle.");

  if (!startBluetooth()) {
    Serial.println("Bluetooth did not start. Reset the board and try again.");
    while (true) {
      delay(1000);
    }
  }

  lastSendMs = millis() - kSendIntervalMs;
}

void loop() {
  updateButton();
  applyLed(bleServer && bleServer.getConnectedCount() > 0);

  if ((millis() - lastSendMs) >= kSendIntervalMs) {
    lastSendMs = millis();
    publishTelemetry();
  }

  delay(10);
}
