// I2C scanner. Prints the address of every device that answers on Wire (pins 20 SDA / 21 SCL on GIGA R1).
// Expected on the bench: 0x4B = BNO08x IMU, 0x29 = VL53L5CX ToF (board label "ADR 0x52" is the 8-bit form).
#include <Wire.h>

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
}

void loop() {
  Serial.println("Scanning...");
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found device at 0x");
      Serial.println(a, HEX);
    }
  }
  delay(2000);
}
