#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ==========================================
// CONFIGURATION & PINS
// ==========================================
#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT   64
#define OLED_RESET      -1
#define SCREEN_ADDRESS  0x3C

#define I2C_SDA         8
#define I2C_SCL         9
#define BUZZER_PIN      6

#define FRONT_MAC       "b9:41:fa:00:46:64"
#define REAR_MAC        "b9:41:fa:00:48:81"

// Calibrated from BE16 = 164 @ 10 PSI and BE16 = 315 @ 32 PSI
#define PSI_SCALE       0.145695f
#define PSI_OFFSET      -13.894f
#define TEMP_OFFSET_C   50.0f

// Pressure warning thresholds (PSI)
#define PSI_MIN_SAFE    24.0f
#define PSI_MAX_SAFE    44.0f

// Buzzer pulse timing (ms)
#define BUZZ_ON_MS      150
#define BUZZ_OFF_MS     350

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

struct TireData {
  float pressurePsi;
  float temp;
  float voltage;
  unsigned long lastUpdate;
  bool active;
  bool hasConnectedOnce;
  uint16_t lastEndingBytes;
  bool hasLastEnding;
};

TireData frontTire = {0.0f, 0.0f, 3.0f, 0, false, false, 0, false};
TireData rearTire  = {0.0f, 0.0f, 3.0f, 0, false, false, 0, false};

bool displayNeedsUpdate = true;
unsigned long lastPacketCheck = 0;

bool buzzerState = false;
unsigned long lastBuzzToggle = 0;

bool isTireOutOfRange(const TireData& tire) {
  if (!tire.hasConnectedOnce || !tire.active) return false;
  return (tire.pressurePsi < PSI_MIN_SAFE) || (tire.pressurePsi > PSI_MAX_SAFE);
}

const char* tireAlertLabel(const TireData& tire) {
  if (!tire.hasConnectedOnce || !tire.active) return "";
  if (tire.pressurePsi < PSI_MIN_SAFE) return "LOW!";
  if (tire.pressurePsi > PSI_MAX_SAFE) return "HIGH!";
  return "";
}

void updateBuzzer() {
  bool anyAlert = isTireOutOfRange(frontTire) || isTireOutOfRange(rearTire);
  unsigned long now = millis();

  if (!anyAlert) {
    if (buzzerState) {
      buzzerState = false;
      digitalWrite(BUZZER_PIN, LOW);
      Serial.println("[BUZZER] OFF");
    }
    return;
  }

  unsigned long interval = buzzerState ? BUZZ_ON_MS : BUZZ_OFF_MS;
  if (now - lastBuzzToggle >= interval) {
    lastBuzzToggle = now;
    buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
    Serial.print("[BUZZER] ");
    Serial.println(buzzerState ? "BEEP ON" : "BEEP OFF");
  }
}

// ==========================================
// BLE SCAN CALLBACKS & DECODER
// ==========================================
class TPMSCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* device) override {
    String mac = String(device->getAddress().toString().c_str());
    mac.toLowerCase();

    String position = "";
    if (mac == FRONT_MAC) position = "FRONT";
    else if (mac == REAR_MAC) position = "REAR";
    else return;

    if (device->haveManufacturerData()) {
      std::string data = device->getManufacturerData();
      if (data.length() < 11) return;

      TireData* tire = (mac == FRONT_MAC) ? &frontTire : &rearTire;

      size_t len = data.length();
      const uint8_t* bytes = reinterpret_cast<const uint8_t*>(data.data());

      uint16_t currentEndingBytes = (uint16_t)bytes[len - 2] |
                                    ((uint16_t)bytes[len - 1] << 8);

      uint8_t statusFlag = bytes[0];
      unsigned long now = millis();

      if (!tire->hasLastEnding || currentEndingBytes != tire->lastEndingBytes || statusFlag == 0x04) {
        tire->lastEndingBytes = currentEndingBytes;
        tire->hasLastEnding = true;

        Serial.print("[PACKET CHANGED] ");
        Serial.print(position);
        Serial.print(" | Hex: ");
        for (size_t i = 0; i < len; i++) {
          if (bytes[i] < 0x10) Serial.print("0");
          Serial.print(bytes[i], HEX);
          Serial.print(" ");
        }
        Serial.println();

        if (statusFlag == 0x04) {
          tire->active = false;
          tire->pressurePsi = 0.0f;
          tire->hasConnectedOnce = true;
          tire->lastUpdate = now;
          displayNeedsUpdate = true;

          Serial.print("[TPMS DECODED] ");
          Serial.print(position);
          Serial.println(" | State: 0x4 | Unplugged (0.0 PSI)");
        }
        else if (statusFlag == 0x05) {
          uint8_t b3 = bytes[3];
          uint8_t b4 = bytes[4];
          uint8_t b5 = bytes[5];
          uint8_t b6 = bytes[6];

          // Big-endian 16-bit (b4 high, b5 low)
          uint16_t rawBE16 = ((uint16_t)b4 << 8) | b5;

          float pressurePsi = ((float)rawBE16 * PSI_SCALE) + PSI_OFFSET;
          if (pressurePsi < 0.0f) pressurePsi = 0.0f;

          float tempC = (float)b3 - TEMP_OFFSET_C;

          tire->pressurePsi = pressurePsi;
          tire->temp = tempC;
          tire->voltage = 3.0f;
          tire->lastUpdate = now;
          tire->active = true;
          tire->hasConnectedOnce = true;
          displayNeedsUpdate = true;

          Serial.print("[TPMS DECODED] ");
          Serial.print(position);
          Serial.print(" | State: 0x5 | b4=");
          Serial.print(b4, HEX);
          Serial.print(" b5=");
          Serial.print(b5, HEX);
          Serial.print(" b6=");
          Serial.print(b6, HEX);
          Serial.print(" | BE16=");
          Serial.print(rawBE16);
          Serial.print(" | Press: ");
          Serial.print(pressurePsi, 1);
          Serial.print(" PSI | Temp: ");
          Serial.print(tempC, 0);
          Serial.println(" C");
        }
        else if (statusFlag == 0x06) {
          if (tire->hasConnectedOnce) {
            tire->lastUpdate = now;
            displayNeedsUpdate = true;

            Serial.print("[TPMS DECODED] ");
            Serial.print(position);
            Serial.print(" | State: 0x6 | Maintaining PSI: ");
            Serial.print(tire->pressurePsi, 1);
            Serial.println(" PSI");
          }
        }
      }
    }
  }
};

TPMSCallbacks callbacks;

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Wire.begin(I2C_SDA, I2C_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("OLED allocation failed"));
    while (1);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 20);
  display.println(F(" TPMS MONITOR "));
  display.println(F(" Initializing BLE..."));
  display.display();
  delay(1500);

  NimBLEDevice::init("");
  NimBLEScan* pBLEScan = NimBLEDevice::getScan();
  pBLEScan->setScanCallbacks(&callbacks, false);
  pBLEScan->setActiveScan(false);
  pBLEScan->setInterval(45);
  pBLEScan->setWindow(45);
  pBLEScan->setMaxResults(0);
  pBLEScan->start(0, false);
}

void updateDisplay() {
  display.clearDisplay();
  display.drawFastVLine(64, 0, 64, SSD1306_WHITE);

  // --- FRONT COLUMN ---
  display.setTextSize(1);
  display.setCursor(3, 0);
  display.print(F("FRONT"));
  const char* frontAlert = tireAlertLabel(frontTire);
  if (frontAlert[0] != '\0') {
    display.setCursor(38, 0);
    display.print(frontAlert);
  }

  if (frontTire.hasConnectedOnce && frontTire.active) {
    display.setCursor(3, 11);
    display.setTextSize(2);
    display.print(frontTire.pressurePsi, 1);

    display.setTextSize(1);
    display.setCursor(3, 29);
    display.print(F("PSI"));

    display.setCursor(3, 41);
    display.print((int)frontTire.temp);
    display.print(F("C "));
    display.print(frontTire.voltage, 1);
    display.print(F("V"));
  } else if (frontTire.hasConnectedOnce && !frontTire.active) {
    display.setCursor(3, 11);
    display.setTextSize(2);
    display.print(F("0.0"));

    display.setTextSize(1);
    display.setCursor(3, 29);
    display.print(F("PSI"));

    display.setCursor(3, 41);
    display.print(F("Unplugged"));
  } else {
    display.setCursor(3, 25);
    display.setTextSize(1);
    display.print(F("Waiting"));
  }

  // --- REAR COLUMN ---
  display.setTextSize(1);
  display.setCursor(68, 0);
  display.print(F("REAR"));
  const char* rearAlert = tireAlertLabel(rearTire);
  if (rearAlert[0] != '\0') {
    display.setCursor(98, 0);
    display.print(rearAlert);
  }

  if (rearTire.hasConnectedOnce && rearTire.active) {
    display.setCursor(68, 11);
    display.setTextSize(2);
    display.print(rearTire.pressurePsi, 1);

    display.setTextSize(1);
    display.setCursor(68, 29);
    display.print(F("PSI"));

    display.setCursor(68, 41);
    display.print((int)rearTire.temp);
    display.print(F("C "));
    display.print(rearTire.voltage, 1);
    display.print(F("V"));
  } else if (rearTire.hasConnectedOnce && !rearTire.active) {
    display.setCursor(68, 11);
    display.setTextSize(2);
    display.print(F("0.0"));

    display.setTextSize(1);
    display.setCursor(68, 29);
    display.print(F("PSI"));

    display.setCursor(68, 41);
    display.print(F("Unplugged"));
  } else {
    display.setCursor(68, 25);
    display.setTextSize(1);
    display.print(F("Waiting"));
  }

  display.display();
}

void loop() {
  updateBuzzer();

  if (displayNeedsUpdate) {
    displayNeedsUpdate = false;
    updateDisplay();
  }

  NimBLEScan* pBLEScan = NimBLEDevice::getScan();

  if (!pBLEScan->isScanning()) {
    pBLEScan->start(0, false);
  } else {
    unsigned long currentMillis = millis();
    if (currentMillis - lastPacketCheck > 5000) {
      lastPacketCheck = currentMillis;
      pBLEScan->stop();
      delay(50);
      pBLEScan->start(0, false);
    }
  }
}
