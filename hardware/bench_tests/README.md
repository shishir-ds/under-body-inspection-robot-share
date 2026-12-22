# Bench test sketches (Arduino GIGA R1)

One folder per sketch (Arduino needs the folder name to match the .ino name). Open the .ino in Arduino IDE 2.x,
board "Arduino GIGA R1", Serial Monitor 115200.

| Folder | Purpose | Expected result |
|---|---|---|
| `i2c_scanner` | list devices on Wire (pins 20/21) | 0x4B IMU, 0x29 ToF |
| `imu_bno08x` | read yaw/pitch/roll from the BNO08x | numbers follow hand movement |
| `imu_tof_combined` | IMU + ToF on the same bus | yaw/pitch/roll and nearest ToF zone |
| `mux_scan` | PCA9548A/TCA9548A mux (0x70), scan all 8 channels | mux at 0x70, sensors listed per channel |
| `camera_test` | camera_test.py lists cameras and saves a frame; camera_live.py shows a live window | OV5640 is index 0 on the Mac |

Wiring and colours for each part: `docs/WIRING_LOG.md`. Add every new test sketch here.
