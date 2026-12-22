// IMU (BNO08x @0x4B) + ToF (VL53L5CX @0x29) on the same I2C bus (Wire: pin 20 SDA, pin 21 SCL).
// Libraries: "Adafruit BNO08x" and "SparkFun VL53L5CX Arduino Library". Serial Monitor 115200.
// ToF start-up uploads its firmware: expect about 10 s before the first line.
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_BNO08x.h>

SparkFun_VL53L5CX tof;
VL53L5CX_ResultsData tofData;
Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t v;

float yaw = 0, pitch = 0, roll = 0;
int nearestMm = -1;
unsigned long lastPrint = 0;

void setReports() { bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000); }

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Wire.begin();
  Wire.setClock(400000);

  if (!bno08x.begin_I2C(0x4B, &Wire)) { Serial.println("IMU not found"); while (1) delay(10); }
  setReports();
  Serial.println("IMU ok. Starting ToF (about 10 s)...");

  if (!tof.begin()) { Serial.println("ToF not found"); while (1) delay(10); }
  tof.setResolution(8 * 8);
  tof.setRangingFrequency(10);
  tof.startRanging();
  Serial.println("ToF ok.");
}

void loop() {
  if (bno08x.wasReset()) setReports();
  if (bno08x.getSensorEvent(&v) && v.sensorId == SH2_GAME_ROTATION_VECTOR) {
    float w = v.un.gameRotationVector.real, x = v.un.gameRotationVector.i;
    float y = v.un.gameRotationVector.j,    z = v.un.gameRotationVector.k;
    yaw   = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * 180.0 / PI;
    pitch = asin(2 * (w * y - z * x)) * 180.0 / PI;
    roll  = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * 180.0 / PI;
  }
  if (tof.isDataReady() && tof.getRangingData(&tofData)) {
    nearestMm = 4000;
    for (int i = 0; i < 64; i++) {
      int d = tofData.distance_mm[i];
      if (d > 0 && d < nearestMm) nearestMm = d;
    }
  }
  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.print("yaw "); Serial.print(yaw, 1);
    Serial.print("  pitch "); Serial.print(pitch, 1);
    Serial.print("  roll "); Serial.print(roll, 1);
    Serial.print("  | nearest ToF zone mm: "); Serial.println(nearestMm);
  }
}
