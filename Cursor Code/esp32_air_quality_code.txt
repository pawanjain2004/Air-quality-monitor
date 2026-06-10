/*
  ESP32 Air Quality Monitoring + Filtration Control
  Board: ESP32 Dev Board (Arduino IDE)

  Required libraries (install from Arduino Library Manager):
  1) Adafruit BME680 Library
  2) Adafruit Unified Sensor
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>

// ==============================
// Pin assignments (as requested)
// ==============================
static const int PIN_PM_RX = 16;      // ESP32 RX2  <- PMS5003 TXD
static const int PIN_PM_TX = 17;      // ESP32 TX2  -> PMS5003 RXD
static const int PIN_BME_SDA = 21;    // BME680 SDA
static const int PIN_BME_SCL = 22;    // BME680 SCL
static const int PIN_MQ2_ANALOG = 34; // MQ-2 AO
static const int PIN_MQ2_DIGITAL = 25;// MQ-2 DO
static const int PIN_RELAY = 26;      // Relay IN

// ==============================
// Relay behavior configuration
// ==============================
static const bool RELAY_ACTIVE_LOW = true;  // Most relay modules are active LOW

// Main PM2.5 thresholds (editable)
static const uint16_t PM25_RELAY_ON  = 80;  // Turn relay ON at/above this
static const uint16_t PM25_RELAY_OFF = 50;  // Turn relay OFF at/below this

// Optional MQ-2 secondary trigger (editable)
static const bool USE_MQ2_TRIGGER = true;
static const int MQ2_RELAY_ON  = 2500;  // Analog threshold to force ON
static const int MQ2_RELAY_OFF = 2200;  // Analog threshold to allow OFF (hysteresis)

// Timing (non-blocking)
static const uint32_t PM_POLL_INTERVAL_MS   = 100;
static const uint32_t BME_READ_INTERVAL_MS  = 2000;
static const uint32_t PRINT_INTERVAL_MS     = 2000;
static const uint32_t PM_DATA_TIMEOUT_MS    = 10000;
static const uint32_t PM_WARN_INTERVAL_MS   = 5000;

// PMS5003 frame constants
static const uint8_t PMS_FRAME_LEN = 32; // 2 bytes header + 30 bytes payload/checksum

HardwareSerial PMSerial(2);
Adafruit_BME680 bme;

// ==============================
// Data structures
// ==============================
struct PMData {
  uint16_t pm1_0 = 0;
  uint16_t pm2_5 = 0;
  uint16_t pm10  = 0;
};

struct BMEData {
  float temperatureC = NAN;
  float humidityPct = NAN;
  float pressureHpa = NAN;
  float gasOhms = NAN;
};

// Global state
PMData pmData;
BMEData bmeData;

bool relayState = false;
bool bmeAvailable = false;
bool pmValidFresh = false;

int mq2Analog = 0;
int mq2Digital = HIGH;

uint32_t lastPmPollMs = 0;
uint32_t lastBmeReadMs = 0;
uint32_t lastPrintMs = 0;
uint32_t lastPmValidMs = 0;
uint32_t lastPmWarnMs = 0;

// ==============================
// Helpers
// ==============================
enum PMReadStatus : uint8_t {
  PM_NO_FRAME = 0,
  PM_VALID_FRAME,
  PM_INVALID_FRAME
};

void setRelay(bool on) {
  relayState = on;
  digitalWrite(PIN_RELAY, RELAY_ACTIVE_LOW ? !on : on);
}

PMReadStatus readPMS5003Frame(PMData &out) {
  // Stream parser: collects bytes until one full frame is found
  static uint8_t buf[PMS_FRAME_LEN];
  static uint8_t idx = 0;

  while (PMSerial.available() > 0) {
    uint8_t b = static_cast<uint8_t>(PMSerial.read());

    if (idx == 0) {
      if (b != 0x42) continue;      // first header byte
      buf[idx++] = b;
      continue;
    }

    if (idx == 1) {
      if (b != 0x4D) {              // second header byte
        idx = 0;
        continue;
      }
      buf[idx++] = b;
      continue;
    }

    // Fill remaining frame bytes
    buf[idx++] = b;

    // Verify expected payload length as soon as length bytes are available
    if (idx == 4) {
      uint16_t frameLen = (static_cast<uint16_t>(buf[2]) << 8) | buf[3];
      if (frameLen != 28) {
        idx = 0; // resync if unexpected frame length
      }
    }

    if (idx >= PMS_FRAME_LEN) {
      // Checksum over first 30 bytes
      uint16_t sum = 0;
      for (uint8_t i = 0; i < 30; i++) {
        sum += buf[i];
      }
      uint16_t checksum = (static_cast<uint16_t>(buf[30]) << 8) | buf[31];

      idx = 0; // reset parser for next frame

      if (sum != checksum) {
        return PM_INVALID_FRAME;
      }

      // "Atmospheric environment" values (commonly used):
      // PM1.0 at bytes 10-11, PM2.5 at 12-13, PM10 at 14-15
      out.pm1_0 = (static_cast<uint16_t>(buf[10]) << 8) | buf[11];
      out.pm2_5 = (static_cast<uint16_t>(buf[12]) << 8) | buf[13];
      out.pm10  = (static_cast<uint16_t>(buf[14]) << 8) | buf[15];
      return PM_VALID_FRAME;
    }
  }

  return PM_NO_FRAME;
}

void initBME680() {
  // Try common I2C addresses
  if (bme.begin(0x76)) {
    bmeAvailable = true;
  } else if (bme.begin(0x77)) {
    bmeAvailable = true;
  } else {
    bmeAvailable = false;
    Serial.println("[ERROR] BME680 not found at 0x76 or 0x77. Check wiring/power.");
    return;
  }

  // Recommended settings for stable environmental readings
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150); // 320C for 150 ms
}

void updateMQ2() {
  mq2Analog = analogRead(PIN_MQ2_ANALOG);
  mq2Digital = digitalRead(PIN_MQ2_DIGITAL);
}

void updateBME680() {
  if (!bmeAvailable) return;

  if (!bme.performReading()) {
    Serial.println("[WARN] BME680 reading failed.");
    return;
  }

  bmeData.temperatureC = bme.temperature;
  bmeData.humidityPct  = bme.humidity;
  bmeData.pressureHpa  = bme.pressure / 100.0f; // Pa -> hPa
  bmeData.gasOhms      = bme.gas_resistance;
}

void updateRelayLogic() {
  pmValidFresh = (millis() - lastPmValidMs) <= PM_DATA_TIMEOUT_MS;

  bool pmTriggerOn  = pmValidFresh && (pmData.pm2_5 >= PM25_RELAY_ON);
  bool pmTriggerOff = pmValidFresh && (pmData.pm2_5 <= PM25_RELAY_OFF);

  bool mqTriggerOn = false;
  bool mqTriggerOff = true; // if MQ trigger disabled, it won't block turn-off
  if (USE_MQ2_TRIGGER) {
    mqTriggerOn  = (mq2Analog >= MQ2_RELAY_ON);
    mqTriggerOff = (mq2Analog <= MQ2_RELAY_OFF);
  }

  // Hysteresis logic:
  // - OFF -> ON when any trigger enters "high" condition
  // - ON -> OFF only when PM is safe/unavailable AND MQ is safe
  if (!relayState) {
    if (pmTriggerOn || mqTriggerOn) {
      setRelay(true);
    }
  } else {
    bool pmSafeOrUnavailable = (!pmValidFresh) || pmTriggerOff;
    if (pmSafeOrUnavailable && mqTriggerOff) {
      setRelay(false);
    }
  }
}

void printStatus() {
  Serial.println("========================================");
  Serial.print("PM1.0: ");
  if (pmValidFresh) Serial.print(pmData.pm1_0); else Serial.print("N/A");
  Serial.println(" ug/m3");

  Serial.print("PM2.5: ");
  if (pmValidFresh) Serial.print(pmData.pm2_5); else Serial.print("N/A");
  Serial.println(" ug/m3");

  Serial.print("PM10 : ");
  if (pmValidFresh) Serial.print(pmData.pm10); else Serial.print("N/A");
  Serial.println(" ug/m3");

  Serial.print("Temperature: ");
  if (bmeAvailable && !isnan(bmeData.temperatureC)) Serial.print(bmeData.temperatureC, 2); else Serial.print("N/A");
  Serial.println(" C");

  Serial.print("Humidity   : ");
  if (bmeAvailable && !isnan(bmeData.humidityPct)) Serial.print(bmeData.humidityPct, 2); else Serial.print("N/A");
  Serial.println(" %");

  Serial.print("Pressure   : ");
  if (bmeAvailable && !isnan(bmeData.pressureHpa)) Serial.print(bmeData.pressureHpa, 2); else Serial.print("N/A");
  Serial.println(" hPa");

  Serial.print("Gas Resist.: ");
  if (bmeAvailable && !isnan(bmeData.gasOhms)) Serial.print(bmeData.gasOhms, 0); else Serial.print("N/A");
  Serial.println(" ohms");

  Serial.print("MQ2 Analog : ");
  Serial.println(mq2Analog);

  Serial.print("MQ2 Digital: ");
  Serial.println(mq2Digital == HIGH ? "HIGH" : "LOW");

  Serial.print("Relay State: ");
  Serial.println(relayState ? "ON" : "OFF");

  if (!pmValidFresh) {
    Serial.println("[WARN] PM sensor data unavailable/stale.");
  }
  if (!bmeAvailable) {
    Serial.println("[WARN] BME680 not detected.");
  }
  Serial.println("========================================");
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // Relay and MQ-2 pin setup
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_MQ2_DIGITAL, INPUT);
  setRelay(false); // start with relay OFF

  // I2C for BME680
  Wire.begin(PIN_BME_SDA, PIN_BME_SCL);
  initBME680();

  // UART2 for PMS5003
  PMSerial.begin(9600, SERIAL_8N1, PIN_PM_RX, PIN_PM_TX);

  Serial.println("ESP32 Air Quality Monitor started.");
  Serial.println("Waiting for sensor data...");
}

void loop() {
  uint32_t now = millis();

  // Fast polling of PM UART (non-blocking)
  if (now - lastPmPollMs >= PM_POLL_INTERVAL_MS) {
    lastPmPollMs = now;
    PMReadStatus st = readPMS5003Frame(pmData);
    if (st == PM_VALID_FRAME) {
      lastPmValidMs = now;
    } else if (st == PM_INVALID_FRAME) {
      if (now - lastPmWarnMs >= PM_WARN_INTERVAL_MS) {
        lastPmWarnMs = now;
        Serial.println("[WARN] PMS5003 frame checksum/format invalid.");
      }
    }
  }

  // Periodic BME680 read
  if (now - lastBmeReadMs >= BME_READ_INTERVAL_MS) {
    lastBmeReadMs = now;
    updateBME680();
  }

  // MQ2 can be sampled every loop (quick)
  updateMQ2();

  // Update relay based on thresholds + hysteresis
  updateRelayLogic();

  // Periodic status output
  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;
    printStatus();
  }
}
