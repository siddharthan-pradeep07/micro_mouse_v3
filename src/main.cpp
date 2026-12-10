#include <Arduino.h>
#include <Wire.h>

#define USE_VL53L1X 0   // 0 or one, testing with 0. will edit ones I run it

#if USE_VL53L1X
  #include <VL53L1X.h>
  VL53L1X sensors[4];
#else
  #include <VL53L0X.h>
  VL53L0X sensors[4];
#endif

constexpr uint8_t MUX_ADDR = 0x70;
constexpr uint8_t NUM_SENSORS = 4;
const char* names[NUM_SENSORS] = {"L", "FL", "FR", "R"};

void muxSelect(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

void halt(const char* msg, uint8_t i) {
  Serial.printf("ERROR: %s (sensor %s, channel %u)\n", msg, names[i], i);
  while (true) delay(1000);
}

void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 3000) delay(10);

  Wire.begin();
  Wire.setClock(400000);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    muxSelect(i);
    sensors[i].setTimeout(200);

#if USE_VL53L1X
    if (!sensors[i].init()) halt("init failed", i);
    sensors[i].setDistanceMode(VL53L1X::Short);
    sensors[i].setMeasurementTimingBudget(20000);
    sensors[i].startContinuous(20);
#else
    if (!sensors[i].init(true)) halt("init failed", i);
    sensors[i].setMeasurementTimingBudget(20000);
    sensors[i].startContinuous();
#endif
    Serial.printf("Sensor %s ready on channel %u\n", names[i], i);
  }
  Serial.println("Starting readings...\n");
}

void loop() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    muxSelect(i);
#if USE_VL53L1X
    sensors[i].read();
    uint16_t mm = sensors[i].ranging_data.range_mm;
#else
    uint16_t mm = sensors[i].readRangeContinuousMillimeters();
#endif
    if (sensors[i].timeoutOccurred()) Serial.printf("%-2s: TIMEOUT  ", names[i]);
    else                              Serial.printf("%-2s: %4u mm  ", names[i], mm);
  }
  Serial.println();
  delay(50);
}