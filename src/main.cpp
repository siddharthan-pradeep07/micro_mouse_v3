#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

constexpr uint8_t MUX_ADDRESS = 0x70;
constexpr uint8_t SENSOR_COUNT = 4;
constexpr uint8_t WINDOW_SIZE = 5;
constexpr uint8_t MAX_FAILS_BEFORE_RESTART = 5;
constexpr uint16_t MIN_VALID_RANGE_MM = 30;
constexpr uint16_t MAX_VALID_RANGE_MM = 1200;
constexpr uint32_t TIMING_BUDGET_US = 33000;
constexpr float SMOOTHING_FACTOR = 0.3f;

const char* sensorNames[SENSOR_COUNT] = {"L", "FL", "FR", "R"};

VL53L0X sensors[SENSOR_COUNT];
uint8_t failCount[SENSOR_COUNT];
uint16_t window[SENSOR_COUNT][WINDOW_SIZE];
uint8_t windowFill[SENSOR_COUNT];
uint8_t windowHead[SENSOR_COUNT];
float smoothed[SENSOR_COUNT];

void selectChannel(uint8_t channel) {
  Wire.beginTransmission(MUX_ADDRESS);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

void resetFilter(uint8_t index) {
  windowFill[index] = 0;
  windowHead[index] = 0;
  smoothed[index] = 0;
}

bool startSensor(uint8_t index) {
  selectChannel(index);
  sensors[index].setTimeout(100);

  if (!sensors[index].init(true)) {
    return false;
  }

  sensors[index].setMeasurementTimingBudget(TIMING_BUDGET_US);
  sensors[index].startContinuous();
  failCount[index] = 0;
  resetFilter(index);
  return true;
}

void addToWindow(uint8_t index, uint16_t value) {
  window[index][windowHead[index]] = value;
  windowHead[index] = (windowHead[index] + 1) % WINDOW_SIZE;
  if (windowFill[index] < WINDOW_SIZE) {
    windowFill[index]++;
  }
}

uint16_t medianOfWindow(uint8_t index) {
  uint16_t sorted[WINDOW_SIZE];
  uint8_t count = windowFill[index];

  for (uint8_t i = 0; i < count; i++) {
    sorted[i] = window[index][i];
  }

  for (uint8_t i = 1; i < count; i++) {
    uint16_t current = sorted[i];
    int8_t j = i - 1;
    while (j >= 0 && sorted[j] > current) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = current;
  }

  return sorted[count / 2];
}

void setup() {
  Serial.begin(115200);

  uint32_t startTime = millis();
  while (!Serial && millis() - startTime < 3000) {
    delay(10);
  }

  Wire.begin();
  Wire.setClock(100000);

  Wire.beginTransmission(MUX_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("Multiplexer not found at 0x70");
    while (true) {
      delay(1000);
    }
  }

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    if (startSensor(i)) {
      Serial.printf("Sensor %s started on channel %u\n", sensorNames[i], i);
    } else {
      Serial.printf("Sensor %s failed to start on channel %u\n", sensorNames[i], i);
      failCount[i] = MAX_FAILS_BEFORE_RESTART;
    }
  }

  Serial.println("Reading distances (filtered, raw in brackets)\n");
}

void loop() {
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    selectChannel(i);
    uint16_t raw = sensors[i].readRangeContinuousMillimeters();
    bool timedOut = sensors[i].timeoutOccurred();
    bool valid = !timedOut && raw >= MIN_VALID_RANGE_MM && raw <= MAX_VALID_RANGE_MM;

    if (valid) {
      failCount[i] = 0;
      addToWindow(i, raw);

      float middle = medianOfWindow(i);
      if (smoothed[i] == 0) {
        smoothed[i] = middle;
      } else {
        smoothed[i] += SMOOTHING_FACTOR * (middle - smoothed[i]);
      }

      Serial.printf("%-2s:%4.0f (%4u)  ", sensorNames[i], smoothed[i], raw);
    } else {
      if (failCount[i] < 255) {
        failCount[i]++;
      }
      Serial.printf("%-2s: ----        ", sensorNames[i]);
    }

    if (failCount[i] >= MAX_FAILS_BEFORE_RESTART) {
      startSensor(i);
    }
  }

  Serial.println();
}