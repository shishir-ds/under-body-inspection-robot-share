// PCA9548A / TCA9548A I2C mux scan (HW-617 board, address 0x70).
// Wiring: mux VIN -> GIGA 3.3V (NEVER 5V), GND -> GND, SDA -> pin 20, SCL -> pin 21. A0/A1/A2/RST unconnected.
// Prints what is on the main bus, then what is behind each of the 8 channels. Serial Monitor 115200.
#include <Wire.h>

#define MUX_ADDR 0x70

void muxSelect(int ch) {            // ch 0..7, or -1 = all channels off
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(ch < 0 ? 0 : (1 << ch));
  Wire.endTransmission();
}

void scan() {
  bool any = false;
  for (byte a = 1; a < 127; a++) {
    if (a == MUX_ADDR) continue;
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print("  found 0x"); Serial.println(a, HEX);
      any = true;
    }
  }
  if (!any) Serial.println("  (nothing)");
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
}

void loop() {
  Wire.beginTransmission(MUX_ADDR);
  Serial.println(Wire.endTransmission() == 0 ? "Mux found at 0x70" : "MUX NOT FOUND at 0x70");
  muxSelect(-1);
  Serial.println("Main bus (all channels off):");
  scan();
  for (int c = 0; c < 8; c++) {
    muxSelect(c);
    Serial.print("Channel "); Serial.println(c);
    scan();
  }
  muxSelect(-1);
  Serial.println("-----");
  delay(3000);
}
