# Hardware shopping list: inspection crawler (Arduino phase)

As of 2026-11-28. Design basis: `crawler_v5/params.py`, `docs/INSPECTION_PLAN.md`, the project notes. Prices are rough guesses from memory (USD), not quotes: check every datasheet and current stock before paying.

Plan: simple Arduino-class controller on the robot; heavy compute (VLM, mapping, planning) in the cloud, reached through APIs. Later the Jetson takes over on board.

---

## Phase 0: first order (decided 2026-11-29), bench set only

Goal: prove one motor, the sensors and the cameras work together on a bench. **This set cannot drive, navigate or map**: there is no chassis, wheels or battery in it. The Raspberry Pi 5 is skipped for now (about Rs 13,000): a laptop runs the cameras, the cloud API calls and the Arduino link. The same serial protocol and cameras carry over when a Pi or Jetson goes on the robot later. USB 2.0 cables reach about 5 m, so this works on a bench only.

### Already chosen

| Item | Qty | Notes (listing checked 2026-11-29) |
|---|---|---|
| Arduino GIGA R1 WiFi | 1 | 3.3 V logic, 76 GPIO. Its USB-A host port supports keyboards and mass storage, not USB cameras, so cameras go to the laptop. |
| Orange / Pro-Range OG555 12 V 100 RPM gearmotor (Robu) | 1 | 90:1, rated 173.6 N·cm (the listing table says "kg-cm"; read it as N·cm), operating 6 to 18 V, motor 35 mm and gearbox 36 mm diameter, 115 mm long, about 0.7 kg shipped. Full-load current about 4.1 A (from a search summary, unconfirmed). Shaft: **5 mm diameter x 26 mm long (final spec from the seller's table, 2026-12-05)**; still check with the caliper for flats (D-cut) before ordering wheels. Rear shaft for an OE-37 Hall encoder, sold separately. |
| Waveshare OV5640 5MP USB camera, Auto-Focus (AF) version (Robu, SKU 1254989, about Rs 2,729) | 1 | Head camera. 68 deg field of view, head 8.5 x 8.5 mm on a 9 x 62 mm board, 5 V, MJPG/YUV422, 1080p at 30 fps, UVC. Minimum focus distance not published. Its LED cannot be turned off. Gets hot. |
| Innomaker U20CAM-1080P 130 deg USB camera (Amazon.in, about Rs 3,372) | 1 | 32 x 32 mm board, M12 lens (focus can be set by turning the lens), 103 deg horizontal, 1080p at 30 fps. Sensor and shutter type not listed. Test camera for the front or upward position. |

### Also buy for phase 0

| Item | Qty | Spec / note |
|---|---|---|
| OE-37 Hall encoder | 1 | Fits the OG555 rear shaft. Confirm pulses per revolution and that it runs at **3.3 V** (GIGA pins are not 5 V tolerant). |
| BTS7960 motor driver | 1 | 43 A, 12 V, PWM + direction. |
| 12 V 10 A DC power adapter | 1 | Powers the bench instead of a battery. |
| 10 A inline fuse | 1 | Between the adapter and the driver (stall current). |
| Powered USB 3.0 hub, 4 ports | 1 | For the cameras on the laptop. |
| USB-C data cable | 1 | GIGA to laptop. |
| VL53L5CX 8x8 ToF breakout | 1 | Head distance sensor. I2C, 3.3 V. |
| VL53L1X breakouts | 3 | 2 for arm-sensor tests + 1 pointing **up** next to the upward camera (a range source for visual odometry scale and the map). |
| TCA9548A I2C multiplexer | 1 | 8 channels. |
| BNO085 IMU breakout | 1 | I2C, 3.3 V. |
| Breadboard, jumper wires, screw terminals | 1 set | |
| Multimeter, 150 mm digital caliper | 1 each | Caliper: measure the motor shaft and gearbox. |
| Base plate | 1 | 3 to 5 mm aluminium, acrylic or PVC sheet, about 400 x 300 mm for tests. |
| Motor mounts and hardware | 1 set | Clamps or printed brackets for a 36 mm round body, M3 screws, nuts, standoffs. |

### Buy after the phase 0 tests pass
- 3 more OG555 motors, 3 more OE-37 encoders, **1 more BTS7960 driver (decided 2026-12-07: 2 drivers in total, one per side, each runs the front and rear motor of its side in parallel)**.
- 4 wheels, about 64 mm diameter x 36 mm wide, with hubs or couplers for the measured shaft.
- 2 more Innomaker cameras (front + second upward).
- 3 more VL53L1X (6 proximity sensors in all).
- 12 V battery with a **40 A or higher** protection board (4 motors draw about 16 A at rated load), charger, two buck converters, 30 A fuse, e-stop button, 14 AWG motor wire, cable ties.
- A printed checkerboard on a rigid board for camera calibration.

### Do not buy yet
Arm servos and actuators (shoulder and elbow need about 13 N·m), thickness gauge, LED rings, extra Wi-Fi hardware, Raspberry Pi 5 / Jetson.

### Checks when parts arrive
1. **Motor:** measure shaft diameter, length and flats; measure the gearbox height. The gearbox is **36 mm** across and sits on the wheel axle (z = 32 mm), so its top is at 50 mm, **4 mm above the 46 mm chassis top**. Raising the top to 50 mm makes the folded height about 79 mm and the needed car clearance about 99 mm (was 95 mm). Decide before buying the other three. Four motors also add about 2.4 kg (budget was 1.6 kg); the robot would be about 14.4 kg.
2. **Waveshare camera:** photograph printed text at 8, 10, 15 and 20 cm to find the minimum focus; try `v4l2-ctl` focus controls; check the LED glare on shiny metal, the heat after 10 minutes, and the USB cable length and connector.
3. **Innomaker camera:** unscrew the M12 lens to set sharp focus at 10 to 20 cm (the upward cameras look at surfaces about that far away); calibrate the 130 deg distortion with the checkerboard.
4. **Encoder and GIGA:** read counts at 3.3 V and fix the pulses per revolution.
5. **Driver:** run the motor at low duty first; set a firmware current limit.

### Staged plan: what each stage can test

| Stage | Hardware | What it tests |
|---|---|---|
| 0. Bench | This phase 0 order | Spin the motor, read the encoder, run the sensors and cameras on the laptop |
| 1. Hand-pushed rig | Base plate + cameras + upward ToF + IMU + laptop | Record while pushing the board by hand under a car or table, then run visual odometry and the 3D map offline and compare with a tape-measured path |
| 2. Driving base | 4 motors, wheels, chassis, battery | Drive by remote, log wheel odometry, check the EKF against the true path |
| 3. Autonomy | Stage 2 + software | Nav2 driving and the fixed sweep. **Nav2 is not built yet, even in the simulator.** |

Autonomous navigation and 3D mapping cannot be tested with the phase 0 order. The USB cameras give colour only; the real map needs a range source (the upward ToF) because the simulator's depth was exact. Mapping can be tested from stage 1.

The sections below are the full-robot list; the phase 0 section above overrides them for the first order.

---

## 0. Read first: four things that change what you buy

1. **An Arduino cannot stream the cameras.** It can drive motors, read sensors and send small messages to a cloud API. It cannot capture and send 4 camera streams for the cloud VLM and mapping.
   - Strict Arduino route: one small Wi-Fi camera module per camera (Seeed XIAO ESP32S3 Sense), each streaming JPEG over Wi-Fi.
   - Recommended: also buy one Raspberry Pi 5 as the on-robot camera and Wi-Fi bridge. The Jetson replaces it later and the cameras carry over.
2. **The chassis cannot fit the drive motors as drawn.** The chassis interior is 34 mm tall (deck at 12 to 46 mm). The chosen OG555 gearbox is 36 mm across, so on the wheel axle it reaches z = 50 mm, 4 mm above the deck. Raising the top to 50 mm gives a folded height of about 79 mm and a needed car clearance of about 99 mm (was 95 mm). Decide before buying all four motors.
3. **The arm needs far more torque than hobby servos give**: shoulder about 13 to 15 N·m, elbow 12 N·m. For a first prototype buy only the base, sensors and head, and move the arm by hand.
4. **Wi-Fi under a car is poor** (metal blocks it). Buy an external antenna and plan a tether (the plan already mentions a recovery tether).

Robot size for reference: base 600 x 380 mm, overall width 452 mm, folded height 75 mm (needs at least 95 mm car clearance), mass about 13 kg, four 64 mm wheels, skid steer, wheelbase 420 mm, track 416 mm, target speed 0.2 to 0.3 m/s.

---

## A. Buy now: drive, sensing, cameras, controller, comms

| Item | Qty | Key specs | Example part (company) | Approx $ each |
|---|---|---|---|---|
| Drive gearmotor with encoder | 4 | 12 V; 60 to 120 rpm at the wheel; **0.6 N·m continuous or more, 2 N·m stall or more**; quadrature encoder; D-shaft | **Chosen: OG555 12 V 100 RPM, 173.6 N·cm (Robu) + OE-37 encoder** (see Phase 0 and caveat 2). Alternative: Pololu 37D series, about 100:1 | 40 to 60 |
| Wheel / tyre | 4 | **64 mm dia x 36 mm wide**, soft rubber, hub to match the motor shaft | Pololu or Banebots wheel, or a printed hub with a rubber tyre | 10 to 25 |
| Motor driver | 2 (revised 2026-12-07; one per side, two motors in parallel on each, about 8 A at rated load) | 12 V, **20 A or more** (the OG555 draws about 4 A at rated load and much more at stall), PWM + direction, current limit set in firmware | BTS7960 (43 A) module | 8 to 15 |
| Main controller | 1 | Wi-Fi, 3.3 V, many pins (8 encoder, 8 motor PWM/direction, I2C, serial) | **Arduino GIGA R1 WiFi**. Cheaper but tighter: Arduino Nano ESP32 plus an ESP32-S3 board | 70 (GIGA) |
| Camera module (front, 2 upward) | 3 | Wi-Fi JPEG at VGA, 10 fps; roughly 20 x 20 mm | Seeed XIAO ESP32S3 Sense (21 x 17.8 mm) | 14 |
| Camera module (head) | 1 | 5 MP, **autofocus, focus from about 10 cm**; 16 x 16 mm class | OV5640 autofocus module on a XIAO ESP32S3 Sense | 12 to 25 |
| Camera bridge (skipped for now: a laptop does this job; revisit when the robot goes under a car) | 1 | 4 cores, Wi-Fi/Ethernet, CSI + USB for cameras | Raspberry Pi 5 (4 GB) + Camera Module 3 (12 MP, autofocus, 75 deg view, 25 x 24 mm); or Arducam OV9281 global-shutter (1 MP) for the upward cameras | 80 + 25 |
| Multi-zone ToF (head) | 1 | **8 x 8 zones, 15 Hz, up to 4 m, about 63 deg view, I2C**; chip 6.4 x 3 mm | ST VL53L5CX on a breakout (SparkFun, Pololu or Adafruit) | 20 to 30 |
| Proximity ToF (boom, elbow) | 6 (buy 8) | Single zone, **2 cm to 4 m**, I2C; board about 8 x 8 mm | ST VL53L1X, or VL53L4CD (1.2 m, finer) on a small breakout | 8 to 15 |
| I2C multiplexer | 1 | 8 channels (the 6 proximity sensors share one address) | Adafruit TCA9548A | 7 |
| IMU | 1 | 9-axis with onboard orientation, 100 Hz or more | Bosch BNO085 breakout (Adafruit or SparkFun) | 25 |
| Battery monitor | 1 | Voltage and current, I2C | INA226 breakout | 6 |
| LED lights | 3 | White, 5000 K, dimmable, **200 lm or more**; head ring **26 mm outer dia or less**; a small LED beside each upward camera | NeoPixel ring or Jewel; or small white power LEDs with a driver | 5 to 10 |
| Wi-Fi antenna / router | 1 | External antenna with U.FL connector (2.4 and 5 GHz); a workshop router with an uplink to the cloud | Any dual-band router (TP-Link or similar); ESP32-S3 board with U.FL connector | 20 to 40 |

Notes:
- The two upward cameras sit 130 mm off the centre line (moved from 75 mm because the folded arm blocked their view in simulation).
- In simulation, visual odometry needed LEDs next to the upward cameras and a cluttered underbody to find features.

---

## B. Arm actuators (buy after a cardboard mock-up)

| Joint | Range | Torque / force needed | Speed | Suggested part (verify) |
|---|---|---|---|---|
| Yaw turntable | +-270 deg | about 5 N·m | 1.5 rad/s | Dynamixel XM430-W350 (about 4 N·m stall) with a gear reduction, or XM540-W270. Thrust bearing about 70 mm |
| Shoulder | 0 to 110 deg | **about 13 to 15 N·m** | 0.8 rad/s | Dynamixel XM540-W270 (about 10 N·m stall) plus a 2:1 reduction |
| Elbow (pitch) | 0 to 100 deg | about 12 N·m | 0.8 rad/s | Same as shoulder |
| Two telescope stages | 125 mm each | about 80 N each | 0.1 m/s | Linear actuator with feedback, 140 mm stroke, 12 V (e.g. Actuonix L16), or a stepper plus T8 lead screw |
| Head tilt | +-270 deg | about 1 N·m | 2 rad/s | Dynamixel XL430-W250 (about 1.5 N·m stall) |
| Probe gimbal | +-10 deg, passive | none (centring spring) | n/a | Ball joint with a light centring spring |
| Probe plunger | 6 mm travel | spring loaded | n/a | Spring plunger, 6 mm bore |

Joint angles: Dynamixel servos report their own angle. Other joints use an AS5600 or AS5048A magnetic encoder.

---

## C. Power and safety

| Item | Qty | Specs | Example | Approx $ |
|---|---|---|---|---|
| Battery | 1 | 12 V class, **5 to 8 Ah (55 to 90 Wh)**, **25 mm thick at most** (chassis is 34 mm inside), with BMS and fuse. Safer chemistry: 4S LiFePO4 | 3S Li-ion/LiPo pouch pack, or 12.8 V LiFePO4 pack | 50 to 90 |
| Buck converters | 2 | 12 V to 5 V at 5 A (Pi, cameras, LEDs); 12 V to 3.3/5 V for logic | Pololu D24V22F5 or D36V50F5 | 15 to 25 |
| Main fuse + holder | 1 | 30 A automotive blade fuse | any | 5 |
| Emergency stop | 1 | NC mushroom button (22 mm) cutting motor power through a contactor or relay (30 A) | any industrial | 15 to 30 |
| Charger | 1 | Matching chemistry, balance charging | iSDT Q6 or similar | 40 to 80 |

---

## D. Mechanical and bench items

- **Structure:** aluminium sheet or profile, PETG/ABS printed brackets, M2 to M4 fasteners, bearings, T8 lead screws.
- **Test items:**
  - 12 V 10 A bench supply, multimeter, USB logic analyser.
  - Printed checkerboard on a rigid board for camera calibration.
  - Rusty steel plate and ultrasonic couplant gel.
  - Handheld ultrasonic thickness gauge (about 5 MHz, 0.7 to 300 mm steel, e.g. Mitech MT160) to record thickness data now.
- **Thickness probe on the arm:** not Arduino-level. Use the handheld gauge until you pick an embedded 5 MHz probe and pulser.

---

## E. Do not buy yet

- Thermal camera and ultrasound microphone (deferred: the engine is off during inspection).
- LiDAR (decided against: it cannot protect a 5-link arm in a confined space).
- Jetson (later; the cameras and sensors above carry over).

---

## Budget guess

- **Phase 1** (drive, sensors, cameras, power, controller): about **$700 to $1,100**.
- **Arm** actuators and bearings: about **$1,500 to $2,800** (the Dynamixels are most of it).

## Sourcing (India)

Pololu, Dynamixel and Actuonix usually ship from the US or Europe: allow 2 to 4 weeks. For same-week buying, check Robu.in, ThinkRobotics, Robokits or Mouser India. For the BNO085, VL53L5CX, XIAO ESP32S3 Sense and TCA9548A breakouts, start with Robu.in or ThinkRobotics.
