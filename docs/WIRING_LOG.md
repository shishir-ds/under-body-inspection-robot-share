# Robot wiring log

Hardware connections as actually tested on the bench. One section per component. Update after every change.

## How to use this log
- Colours are **verified with a multimeter**, not assumed. Many cables use non-standard colours.
- Power: sensors run on **3.3 V only**. Never put 12 V or 5 V on a sensor pin.
- Wire with the USB cable **unplugged**.

## 1. IMU: BNO08X breakout (BNO085 family), I2C

**Status:** DONE. Powered, detected and reading orientation. Wire mapping verified 2026-12-04 (all cross-checks passed). Breadboard rail read 3.24 V between GND row and 3V3 row with the sensor unplugged. I2C scan on pins 20/21 (`Wire`) found the sensor at **0x4B**.

**Cable:** 5-wire cable with a small white plug that goes into the white socket on the BNO08X board. The metal legs next to the printed labels on the board are the socket's own legs (there are no separate pads to solder a header into).

| Board label | Cable colour | Goes to on Arduino GIGA R1 | Notes |
|---|---|---|---|
| GND | **red** | any GND pin | Colour is non-standard (usually red is power) |
| 3V3 | **black** | 3V3 pin (power header) | Colour is non-standard (usually black is ground). Never 5V |
| SDA | **yellow** | pin 20 (SDA) | Default I2C bus (`Wire`) |
| SCL | **green** | pin 21 (SCL) | The other green / teal wire is the spare |
| spare (5th wire) | the other green / teal | **not connected** | Tape the bare tip. Likely an interrupt or reset line |

**Breadboard layout** (full-size breadboard; holes a-e of a row are connected, f-j of a row are connected, the middle gap is NOT; use only the a-e side). Cable wire in hole **b**, male-to-male jumper to the GIGA in hole **d** of the same row. Picture: `docs/images/breadboard_plan.png`.

| Row | Cable wire (hole b) | Jumper (hole d) goes to |
|---|---|---|
| 5 | red (GND) | GIGA GND |
| 10 | black (3V3) | GIGA 3.3V |
| 15 | yellow (SDA) | GIGA pin 20 (SDA) |
| 20 | green (SCL) | GIGA pin 21 (SCL) |

**How the mapping was found:** multimeter on the beep setting (black probe in COM, red probe in VΩmA), black probe on the board's label leg, red probe on each wire's bare end. The beeping wire is that label. GND-leg to black wire read about 1700 mV (a path through the chips, not a short), no beep.

**Untouched on the board:** the solder-jumper pads marked 0 and 1 (they choose I2C / SPI / UART). Leave as they came. If the I2C scan finds nothing, check these first.

**Bench test:** upload an I2C scanner sketch (`Wire.begin()`, loop addresses 1 to 126, print the ones that answer). Expected address: 0x4A or 0x4B. If nothing is found, try `Wire1` (SDA1 / SCL1, pins D102 / D101) before anything else.

**Software:** Arduino IDE 2.x, board package Arduino Mbed OS Giga Boards 4.6.0, library Adafruit BNO08x. Use the Game Rotation Vector report for heading.

**Safety checklist before power:**
- [x] Mapping found by continuity
- [x] No short between the 3V3 wire and the GND leg
- [x] Red wire does not beep to the 3V3 leg (confirmed 2026-12-04)
- [x] Jumpers to the GIGA checked against the table (3V3 row measured 3.24 V before connecting the sensor)
- [x] I2C scan finds 0x4B (confirmed)
- [x] Heading read with the Adafruit BNO08x library (Game Rotation Vector), `begin_I2C(0x4B, &Wire)`, 115200 baud. Yaw, pitch and roll follow hand movement (confirmed 2026-12-05). Library: Adafruit BNO08x 1.2.7 (with BusIO 1.17.4, Unified Sensor 1.1.15). Board is a 7Semi breakout.

## 2. ToF sensor #1: SmartElex VL53L5CX ToF Imager (8x8 zones), I2C

**Status:** WORKING 2026-12-06 (alone): 8x8 distance frames read with the SparkFun library. Cable path gave no contact on the breadboard (bare tips), so a loose 6-pin header was pressed into the board's six holes and male-to-female jumpers go to the GIGA (GND, 3.3V, pin 20, pin 21). Cable colours still verified: GND black, 3V3 red, SDA white, SCL yellow. IMU + ToF together on one breadboard bus verified 2026-12-06 with `hardware/bench_tests/imu_tof_combined` (IMU 0x4B and ToF 0x29, steady readings). Breadboard rows: 5 GND, 10 3V3, 15 SDA, 20 SCL; IMU wire in column b, GIGA jumper in d, ToF jumper in e. Hand test passed: nearest zone fell from about 600 mm to 140-195 mm with a hand in front, yaw followed rotation. Weak point: the unsoldered header gave intermittent start-up failures. Solder it before mounting on the robot.

**Cable:** 4-wire cable with a white JST-SH plug into either white socket on the board; bare tips at the other end. Board has a 6-hole edge (labels RST, INT, SCL, SDA, 3V3, GND; GND is the hole next to the PWR LED). Photo with marked holes: `<local-path>`.

| Board label | Cable colour | Goes to on Arduino GIGA R1 | Notes |
|---|---|---|---|
| GND | **black** | GND | Same breadboard row as IMU GND (row 5) |
| 3V3 | **red** | 3V3 | Same breadboard row as IMU 3V3 (row 10). Never 5 V |
| SDA | **white** | pin 20 (SDA) | Shared I2C bus with the IMU (row 15) |
| SCL | **yellow** | pin 21 (SCL) | Shared I2C bus with the IMU (row 20) |
| INT, RST | not connected | | Leave open |

**Untouched on the board:** solder-jumper pads INT, LFD, PSU, I2C, and holes VDDA, VDDIO, LP. If the scan finds nothing, tie LP (LPn) to 3V3 as a second step.

**Breadboard:** cable wires go in hole **c** of the IMU's rows (wire in b, jumper in d, so c is free): row 5 black, row 10 red, row 15 white, row 20 yellow.

**Bench test:** I2C scanner should show **0x4B (IMU) and 0x29 (ToF)**. The board's printed ADR 0x52 is the 8-bit form of 0x29. Then the SparkFun VL53L5CX library (firmware upload takes about 10 s on every power-up).

**Safety checklist:**
- [x] Mapping found by continuity
- [ ] Black (GND) to red (3V3) does not beep
- [ ] Wires placed in rows per the table, USB unplugged
- [ ] Scan shows 0x29
- [ ] Distance values read with the SparkFun library

## 3. I2C mux: HW-617 (PCA9548A, address 0x70) and ToF #2, #3

**Status:** bought, not soldered, not wired. ToF #2 and #3 are identical to ToF #1 (SmartElex VL53L5CX, same pinout: GND, 3V3, SDA, SCL, INT, RST).

**Plan (channels):** ToF #1 on channel 0 (SD0/SC0), ToF #2 on channel 1 (SD1/SC1), ToF #3 on channel 2 (SD2/SC2).

| Mux pin | Goes to | Notes |
|---|---|---|
| VIN | GIGA 3.3V | **3.3 V only.** Board pulls its data lines up to VIN, so 5 V would hit the GIGA's 3.3 V pins |
| GND | GIGA GND | |
| SDA / SCL | GIGA pin 20 / pin 21 | Main bus (same bus as the IMU) |
| SDn / SCn | ToF n SDA / SCL | One channel per ToF |
| A0, A1, A2, RST | not connected | Address stays 0x70 |

Each ToF's own 3V3 and GND go to 3.3V / GND (not through the mux).

**Before wiring:** solder headers on the mux (at least GND, VIN, SDA, SCL, SD0-SD2, SC0-SC2) and on all three ToF boards (6 pins each). Press-fit headers gave intermittent failures on ToF #1.

**Bench test:** `hardware/bench_tests/mux_scan`. Expected: "Mux found at 0x70", and 0x29 under channel 0 (then 1 and 2 as the other ToF sensors are added). The IMU (0x4B) stays on the main bus.

**Safety checklist:**
- [ ] Headers soldered
- [ ] No short between VIN and GND on the mux (beep test, USB unplugged)
- [ ] VIN to 3.3V, not 5V
- [ ] mux_scan finds 0x70
- [ ] 0x29 under channel 0, 1, 2

## 4. Camera: OV5640 5MP USB Camera (B), USB 2.0

**Status:** WORKING 2026-12-06 on the Mac (not on the GIGA).

**Connector:** small white plug into the 5-pin socket on the board; pin order printed on the board: 5V, DM, DP, GND, GND (5 V +/- 5 %). The other end of the supplied cable is USB-A, used with a USB-A to USB-C adapter on the Mac. Do not connect it to the GIGA.

**Bench test:** `hardware/bench_tests/camera_test/camera_test.py` (conda python has OpenCV). The camera showed up as index 0 (1280x720, about 16.5 fps in dim light, sharp). The Mac's built-in camera is index 1. Saved frames go in `camera_frames/` (git-ignored).

**Checklist:**
- [x] No short between 5V/D-/D+/GND before plugging in
- [x] Camera detected, sharp frame at 1280x720
- [ ] Frame rate measured in bright light (expect about 30 fps)

## 5. Bench power: SEM-1250-L2 12 V 5 A adapter

**Status:** measured 2026-12-06: **+12.17 V** with no load, centre pin positive, outer sleeve negative (red probe on the centre pin, black on the sleeve, no minus sign). Label: input 100-260 V AC 1.5 A, output 12 V DC 5.0 A max, 5.5 x 2.5 mm barrel plug.

**Use:** one OG555 motor only (about 4 A at rated load; stall draws more and the adapter will limit or shut down). For four motors the robot needs a battery.

**Rules:** wire with the adapter unplugged from the mains; plug in last, unplug first. 5 A fuse in the + wire. Never open the adapter. No metal rings or loose sleeves near the motor. Common GND between the GIGA and the motor driver.

**To buy / confirm:** female 5.5 x 2.5 barrel jack with screw terminals, inline fuse holder + 5 A fuse, 1 mm2 wire, BTS7960 driver (photos pending).

## 6. Next components (to fill in)

- TCA9548A I2C mux
- Buck regulator (set to 3.3 V with the multimeter BEFORE connecting)
- Camera
- BTS7960 motor drivers, 12 V supply, fuse

### Template for a new component
**Status:**

**Cable / connector:**

| Label | Colour | Goes to | Notes |
|---|---|---|---|

**How verified:**

**Bench test and expected result:**

**Safety checklist:**
