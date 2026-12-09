#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t MUX_ADDR = 0x70;
constexpr uint8_t NUM_CHANNELS = 4;

void scan(bool skipMux) {
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (skipMux && addr == MUX_ADDR) continue;
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("0x%02X ", addr);
      found++;
    }
  }
  if (!found) Serial.print("nothing found");
  Serial.println();
}

void muxSelect(uint8_t mask) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(mask);
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 3000) delay(10);

  Wire.begin();          
  Wire.setClock(100000); 
}

void loop() {
  Serial.println("\n===== I2C scan =====");

  muxSelect(0x00);  
  Serial.print("Main bus (expect 0x70): ");
  scan(false);

  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    muxSelect(1 << ch);
    Serial.printf("Channel %u (expect 0x29): ", ch);
    scan(true);
  }
  muxSelect(0x00);

  delay(5000);
}