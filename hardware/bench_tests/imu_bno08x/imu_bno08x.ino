// BNO08x IMU heading test (Game Rotation Vector). Needs library "Adafruit BNO08x" (+ BusIO, Unified Sensor).
// Prints yaw/pitch/roll in degrees at 115200 baud. Sensor at I2C address 0x4B on Wire.
#include <Wire.h>
#include <Adafruit_BNO08x.h>

Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t v;

void setReports() {
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);   // 10,000 us = 100 Hz
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  if (!bno08x.begin_I2C(0x4B, &Wire)) {
    Serial.println("BNO08x not found");
    while (1) delay(10);
  }
  Serial.println("BNO08x found");
  setReports();
}

void loop() {
  if (bno08x.wasReset()) setReports();
  if (!bno08x.getSensorEvent(&v)) return;
  if (v.sensorId == SH2_GAME_ROTATION_VECTOR) {
    float w = v.un.gameRotationVector.real, x = v.un.gameRotationVector.i;
    float y = v.un.gameRotationVector.j,    z = v.un.gameRotationVector.k;
    float yaw   = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * 180.0 / PI;
    float pitch = asin(2 * (w * y - z * x)) * 180.0 / PI;
    float roll  = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * 180.0 / PI;
    Serial.print("yaw "); Serial.print(yaw, 1);
    Serial.print("  pitch "); Serial.print(pitch, 1);
    Serial.print("  roll "); Serial.println(roll, 1);
  }
}
