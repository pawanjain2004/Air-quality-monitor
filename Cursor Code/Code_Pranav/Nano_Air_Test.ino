/*
  Nano_Air_Test.ino
  Target: Arduino Nano (ATmega328P)

  Purpose:
  - Read PMS5003 (print PM2.5 only)
  - Read BME680 (temperature, humidity, pressure, gas resistance)
  - Read MQ-2 (analog + optional digital)
  - Control 5V single-channel relay based on thresholds

  Install these libraries from Arduino IDE Library Manager:
  1) Adafruit BME680 Library
  2) Adafruit Unified Sensor

  Wiring (Arduino Nano):
  ---------------------------------------------------------
  PMS5003 (UART):
    PMS VCC  -> 5V
    PMS GND  -> GND
    PMS TXD  -> D2  (Nano SoftwareSerial RX)
    PMS RXD  -> D3  (Nano SoftwareSerial TX)

  BME680 (I2C):
    BME VCC  -> 3.3V  (preferred for most BME680 boards)
    BME GND  -> GND
    BME SDA  -> A4
    BME SCL  -> A5

  MQ-2 module:
    MQ2 VCC  -> 5V
    MQ2 GND  -> GND
    MQ2 AO   -> A0
    MQ2 DO   -> D4 (optional)

  Relay module (5V, single channel):
    Relay VCC -> 5V
    Relay GND -> GND
    Relay IN  -> D7
  ---------------------------------------------------------
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>

// -----------------------------
// Pin assignments (Nano)
// -----------------------------
const uint8_t PMS_RX_PIN = 2;      // Nano receives from PMS TXD
const uint8_t PMS_TX_PIN = 3;      // Nano transmits to PMS RXD
const uint8_t MQ2_ANALOG_PIN = A0; // MQ-2 AO
const uint8_t MQ2_DIGITAL_PIN = 4; // MQ-2 DO (optional)
const uint8_t RELAY_PIN = 7;       // Relay IN

// -----------------------------
// Relay thresholds (editable)
// All values independently trigger relay ON/OFF
// -----------------------------
const bool RELAY_ACTIVE_LOW = true; // Most relay modules are active LOW

// PM2.5 (ug/m3)
const uint16_t PM25_ON  = 80;
const uint16_t PM25_OFF = 50;

// Temperature (Celsius)
const float TEMP_ON  = 40.0;
const float TEMP_OFF = 35.0;

// Humidity (%)
const float HUM_ON  = 80.0;
const float HUM_OFF = 70.0;

// Gas resistance (ohm) — LOW value means bad air quality
// Relay ON when gas resistance DROPS below ON threshold
const float GAS_ON  = 5000.0;  // ON when gas resistance <= 5000 ohm (poor air)
const float GAS_OFF = 10000.0; // OFF when gas resistance >= 10000 ohm (clean air)

// MQ-2 analog (0..1023)
const int MQ2_ON  = 450;
const int MQ2_OFF = 350;

// -----------------------------
// Timing (non-blocking)
// -----------------------------
const unsigned long PM_POLL_INTERVAL_MS  = 100;
const unsigned long BME_INTERVAL_MS      = 2000;
const unsigned long PRINT_INTERVAL_MS    = 2000;
const unsigned long PM_TIMEOUT_MS        = 10000;
const unsigned long PM_WARN_INTERVAL_MS  = 5000;

SoftwareSerial pmsSerial(PMS_RX_PIN, PMS_TX_PIN); // RX, TX
Adafruit_BME680 bme;

struct PMData {
  uint16_t pm25 = 0; // Print only this PM value
};

struct BMEData {
  float temperature = NAN;
  float humidity = NAN;
  float pressure = NAN;
  float gasResistance = NAN;
};

PMData pm;
BMEData bmeData;

bool relayState = false;
bool bmeOk = false;
bool pmFresh = false;

int mq2Analog = 0;
int mq2Digital = HIGH;

unsigned long lastPmPoll = 0;
unsigned long lastBmeRead = 0;
unsigned long lastPrint = 0;
unsigned long lastPmGood = 0;
unsigned long lastPmWarn = 0;

enum PMReadStatus : uint8_t {
  PM_NO_FRAME = 0,
  PM_VALID_FRAME,
  PM_INVALID_FRAME
};

void setRelay(bool on) {
  relayState = on;
  digitalWrite(RELAY_PIN, RELAY_ACTIVE_LOW ? !on : on);
}

PMReadStatus readPMS5003(PMData &out) {
  // PMS5003 frame = 32 bytes: 0x42 0x4D + 28-byte payload + checksum
  static uint8_t frame[32];
  static uint8_t idx = 0;

  while (pmsSerial.available() > 0) {
    uint8_t b = (uint8_t)pmsSerial.read();

    if (idx == 0) {
      if (b != 0x42) continue;
      frame[idx++] = b;
      continue;
    }

    if (idx == 1) {
      if (b != 0x4D) {
        idx = 0;
        continue;
      }
      frame[idx++] = b;
      continue;
    }

    frame[idx++] = b;

    if (idx == 4) {
      uint16_t len = ((uint16_t)frame[2] << 8) | frame[3];
      if (len != 28) {
        idx = 0; // invalid length, resync
      }
    }

    if (idx >= 32) {
      uint16_t sum = 0;
      for (uint8_t i = 0; i < 30; i++) sum += frame[i];
      uint16_t chk = ((uint16_t)frame[30] << 8) | frame[31];
      idx = 0;

      if (sum != chk) return PM_INVALID_FRAME;

      // Atmospheric PM2.5 bytes: 12-13
      out.pm25 = ((uint16_t)frame[12] << 8) | frame[13];
      return PM_VALID_FRAME;
    }
  }

  return PM_NO_FRAME;
}

void initBME680() {
  // Try common I2C addresses
  if (bme.begin(0x76) || bme.begin(0x77)) {
    bmeOk = true;
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
  } else {
    bmeOk = false;
    Serial.println(F("[ERROR] BME680 not found (0x76/0x77). Check wiring."));
  }
}

void updateBME680() {
  if (!bmeOk) return;
  if (!bme.performReading()) {
    Serial.println(F("[WARN] BME680 read failed."));
    return;
  }

  bmeData.temperature = bme.temperature;
  bmeData.humidity = bme.humidity;
  bmeData.pressure = bme.pressure / 100.0f; // Pa -> hPa
  bmeData.gasResistance = bme.gas_resistance;
}

void updateMQ2() {
  mq2Analog = analogRead(MQ2_ANALOG_PIN);
  mq2Digital = digitalRead(MQ2_DIGITAL_PIN);
}

// Tracks which sensor last triggered the relay ON
char triggerSource[24] = "none";

void updateRelayLogic() {
  pmFresh = (millis() - lastPmGood) <= PM_TIMEOUT_MS;

  // Each sensor independently votes to turn relay ON
  bool pmOn  = pmFresh && (pm.pm25 >= PM25_ON);
  bool pmOff = (!pmFresh) || (pm.pm25 <= PM25_OFF);

  bool tempOn  = bmeOk && !isnan(bmeData.temperature) && (bmeData.temperature >= TEMP_ON);
  bool tempOff = !bmeOk || isnan(bmeData.temperature) || (bmeData.temperature <= TEMP_OFF);

  bool humOn  = bmeOk && !isnan(bmeData.humidity) && (bmeData.humidity >= HUM_ON);
  bool humOff = !bmeOk || isnan(bmeData.humidity) || (bmeData.humidity <= HUM_OFF);

  // Gas resistance: LOW = bad air. Trigger ON if resistance falls below GAS_ON.
  bool gasOn  = bmeOk && !isnan(bmeData.gasResistance) && (bmeData.gasResistance <= GAS_ON);
  bool gasOff = !bmeOk || isnan(bmeData.gasResistance) || (bmeData.gasResistance >= GAS_OFF);

  bool mqOn  = (mq2Analog >= MQ2_ON);
  bool mqOff = (mq2Analog <= MQ2_OFF);

  // Relay turns ON if ANY sensor exceeds its threshold
  bool anyOn  = pmOn  || tempOn  || humOn  || gasOn  || mqOn;
  // Relay turns OFF only when ALL sensors are below their OFF thresholds (hysteresis)
  bool allOff = pmOff && tempOff && humOff && gasOff && mqOff;

  if (!relayState) {
    if (anyOn) {
      setRelay(true);
      // Record which sensor fired (first match wins for label)
      if      (pmOn)   strncpy(triggerSource, "PM2.5", sizeof(triggerSource));
      else if (tempOn) strncpy(triggerSource, "Temperature", sizeof(triggerSource));
      else if (humOn)  strncpy(triggerSource, "Humidity", sizeof(triggerSource));
      else if (gasOn)  strncpy(triggerSource, "Gas Resistance", sizeof(triggerSource));
      else if (mqOn)   strncpy(triggerSource, "MQ2", sizeof(triggerSource));
    }
  } else {
    if (allOff) {
      setRelay(false);
      strncpy(triggerSource, "none", sizeof(triggerSource));
    }
  }
}

void printThresholdStatus(const __FlashStringHelper* label, bool triggered) {
  Serial.print(F("  "));
  Serial.print(label);
  Serial.println(triggered ? F(" >> ABOVE THRESHOLD [!]") : F(" >> OK"));
}

void printData() {
  Serial.println(F("==================================="));

  // --- PM2.5 ---
  Serial.print(F("PM2.5 (ug/m3): "));
  if (pmFresh) {
    Serial.println(pm.pm25);
    printThresholdStatus(F("PM2.5"), pm.pm25 >= PM25_ON);
  } else {
    Serial.println(F("N/A (no fresh PMS data)"));
  }

  // --- BME680 ---
  Serial.print(F("Temperature (C): "));
  if (bmeOk && !isnan(bmeData.temperature)) {
    Serial.println(bmeData.temperature, 2);
    printThresholdStatus(F("Temperature"), bmeData.temperature >= TEMP_ON);
  } else {
    Serial.println(F("N/A"));
  }

  Serial.print(F("Humidity (%): "));
  if (bmeOk && !isnan(bmeData.humidity)) {
    Serial.println(bmeData.humidity, 2);
    printThresholdStatus(F("Humidity"), bmeData.humidity >= HUM_ON);
  } else {
    Serial.println(F("N/A"));
  }

  Serial.print(F("Pressure (hPa): "));
  if (bmeOk && !isnan(bmeData.pressure)) Serial.println(bmeData.pressure, 2);
  else Serial.println(F("N/A"));

  Serial.print(F("Gas Resistance (ohm): "));
  if (bmeOk && !isnan(bmeData.gasResistance)) {
    Serial.println(bmeData.gasResistance, 0);
    printThresholdStatus(F("Gas Resistance"), bmeData.gasResistance <= GAS_ON);
  } else {
    Serial.println(F("N/A"));
  }

  // --- MQ-2 ---
  Serial.print(F("MQ2 Analog (0-1023): "));
  Serial.println(mq2Analog);
  printThresholdStatus(F("MQ2"), mq2Analog >= MQ2_ON);

  Serial.print(F("MQ2 Digital: "));
  Serial.println(mq2Digital == HIGH ? F("HIGH") : F("LOW"));

  // --- Relay decision ---
  Serial.println(F("-----------------------------------"));
  Serial.print(F("Relay State: "));
  Serial.println(relayState ? F("ON") : F("OFF"));

  Serial.print(F("Triggered by: "));
  Serial.println(triggerSource);

  if (!bmeOk)   Serial.println(F("[WARN] BME680 unavailable."));
  if (!pmFresh) Serial.println(F("[WARN] PMS5003 data unavailable/stale."));
  Serial.println(F("==================================="));
}

void setup() {
  Serial.begin(115200);
  pmsSerial.begin(9600);

  pinMode(RELAY_PIN, OUTPUT);
  pinMode(MQ2_DIGITAL_PIN, INPUT);
  setRelay(false);

  Wire.begin(); // Nano default: SDA=A4, SCL=A5
  initBME680();

  Serial.println(F("Nano Air Test started."));
  Serial.println(F("All sensors monitored. Any threshold breach turns relay ON."));
}

void loop() {
  unsigned long now = millis();

  if (now - lastPmPoll >= PM_POLL_INTERVAL_MS) {
    lastPmPoll = now;
    PMReadStatus st = readPMS5003(pm);

    if (st == PM_VALID_FRAME) {
      lastPmGood = now;
    } else if (st == PM_INVALID_FRAME) {
      if (now - lastPmWarn >= PM_WARN_INTERVAL_MS) {
        lastPmWarn = now;
        Serial.println(F("[WARN] PMS5003 invalid frame/checksum."));
      }
    }
  }

  if (now - lastBmeRead >= BME_INTERVAL_MS) {
    lastBmeRead = now;
    updateBME680();
  }

  updateMQ2();
  updateRelayLogic();

  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;
    printData();
  }
}
