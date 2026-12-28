# BO3BO3 - Autonomous Sumo Robot

**MSE254/365 Introduction to Mechatronics · MSA University · Fall 2026 · Team G11**

A two-wheel robot that fights in a sumo ring: it finds the opponent with laser distance sensors, drives under it with a low front wedge, and pushes it out, while four infrared sensors keep it from driving off the edge itself. The chassis is 3D printed in PETG, the brain is an ESP32-S3, and a browser control center is used for testing and manual driving.

<img src="media/photos/hero-campus.jpg" width="820" alt="The BO3BO3 autonomous sumo robot on a wooden bench at MSA University, with the MSA Loves You sign, campus buildings and mosque behind it">

## What it does

- **Autonomous match mode.** After a five second countdown the robot spins slowly on the spot until a ToF sensor finds the opponent, then turns to face it and pushes. If it loses the target it goes back to searching.
- **Edge protection first.** Four IR sensors watch the white border of the ring. When one sees it, the robot backs up and turns, whatever else it was doing. The IMU is a second opinion: if the IR sensors are fooled by reflections or a worn edge, the tracked position still knows the robot is outside the safe radius.
- **Manual mode and testing.** The robot runs its own Wi-Fi access point and a local HTTP API, so the browser control center can read live sensor values, drive it with the Drill Station, run match simulations, and look back at the history.
- **Status on the robot.** A small OLED shows the current state and sensor readings, so the robot can be checked without a phone or laptop.

## Hardware

| Part | Role |
| --- | --- |
| ESP32-S3 (N16R8 board) | Main controller: sensors, motor control, Wi-Fi, USB |
| Cytron MDD10A | Dual motor driver, 10 A per channel, PWM + DIR per motor |
| 2 × 25GA-370 DC gearmotor, 12 V, 210 RPM | Differential drive, with quadrature encoders |
| 3 × ST VL53L1X Time-of-Flight | Opponent detection, front, left and right, up to 4 m |
| TCA9548A I2C multiplexer (0x70) | Lets the three ToF sensors share one bus |
| TDK InvenSense MPU-9250 (0x68) | 9-axis IMU: heading, tilt and impact, position backup |
| 4 × IR reflective edge sensor | White line detection at the ring border |
| SSD1306 OLED, 128 × 64 (0x3C) | Status display on the robot |
| XL4015 buck converter | 12.6 V battery down to the 5 V rail |
| 3S Li-ion pack, 6800 mAh | 12.6 V fully charged, 11.1 V nominal, 1 A fuse, rocker switch |
| 4 × WAGO SPL-82 lever connectors | Shared ground: one wire in from the ESP32, four out to sensors and drivers |
| 14 printed PETG parts | Chassis, deck, lid, motor caps, sensor holders, front ramp |

Sensors and the OLED sit on one I2C bus behind the mux, at 400 kHz. Motor PWM runs at 18 kHz with 8-bit resolution. Everything except the motors runs on the 5 V rail; the motors take battery power directly through the driver.

## How the control works

**Distance.** Each VL53L1X fires a short laser pulse and times the reflection, so distance comes from time of flight. All VL53L1X chips answer at address 0x29, which is why the TCA9548A sits in front of them: it opens one channel at a time, so the firmware reads the front, left and right sensors one after another without them clashing. A reading that does not arrive, or arrives stale, counts as unknown. It is never treated as an enemy.

**Edge.** The four IR sensors are calibrated for the matte black arena and the white border, mounted about 2 cm above the floor. They are the first line of defence, and they also correct the tracked position whenever they see the line, so drift does not build up.

**Position.** The gyro gives heading, the encoders give wheel distance, and together they estimate where the robot is relative to the ring centre. Inside a safe radius the robot keeps fighting; outside it, the robot turns back toward the centre.

**Decisions.** A state machine, with the highest rule that applies winning:

| Priority | Situation | Action | Source |
| --- | --- | --- | --- |
| 1 | Stop command or not armed | Motors disabled | Button |
| 2 | Boundary detected | Back up briefly and turn | IR + IMU zone |
| 3 | Opponent in front | Controlled forward push | Front ToF |
| 4 | Opponent at a side | Turn toward that side | Left / right ToF + IMU |
| 5 | No valid target | Spin on the spot to find one | All ToF empty |

The firmware runs a watchdog and a task watchdog, a PID loop on wheel speed, and ten autonomous strategies plus a neural fighter that can be selected from the control center. It is about 3,200 lines, written for Arduino-ESP32 3.3.12, version 1.3.4+apex.8.

**Interfaces.** The robot serves `GET /api/v1/status`, `GET /api/v1/config` and `POST /api/v1/command` over HTTP at 192.168.4.1 with a bearer token, and the same command set as newline-delimited JSON over native USB at 115200 baud. The browser control center is at [sumo-control-center.vercel.app](https://sumo-control-center.vercel.app); it is the client, the robot is the server.

## Mechanical design

- 260 × 220 mm footprint, 114.8 mm tall, body 200 × 200 mm, about 2 kg.
- 25.8° front ramp on a 220 × 61 × 25 mm carrier across the full body width, so the robot slides under an opponent and lifts it rather than hitting it head on.
- Heavy parts low: battery between the motors on the lower deck, electronics on the upper deck, rear caster. Low centre of gravity and weight on the drive wheels mean grip for pushing and less chance of being tipped.
- 14 printed parts, modelled in Autodesk Inventor, drawn at 1:2.5 on A3. The CAD set includes the main chassis with integrated motor, ramp and caster mounts, the electronics deck, the vented lid, motor caps, ToF and IR holders, the OLED holder and the ramp.

## Repository layout

```
cad/step/          STEP models of the 14 parts and the two assemblies
cad/stl/           STL files, ready to slice
drawings/pdf/      Part and assembly drawings, plus the final A3 assembly sheet
drawings/dxf/      The same drawings as DXF
code/arduino/      BO3BO3_SumoRobot.ino, the full firmware
code/simulink/     Control model used for the simulation
docs/              Project poster and presentation (PDF), circuit notes
media/photos/      Photos of the finished robot
media/videos/      Highlight reel and raw match clips
```

## Media

[![Project poster](docs/poster.png)](docs/poster.pdf)

The poster is also a [PDF](docs/poster.pdf), and the [presentation](docs/presentation.pdf) walks through the electrical, control and mechanical design in more detail.

<table>
  <tr>
    <td><img src="media/photos/robot-01.jpg" width="260" alt="Front three quarter view"></td>
    <td><img src="media/photos/robot-02.jpg" width="260" alt="Side view with the wedge and the wheel"></td>
    <td><img src="media/photos/robot-03.jpg" width="260" alt="Front view of the ramp"></td>
  </tr>
</table>

Match footage, all shot by the team (links open the GitHub player):

- [Highlight, 24 s](media/videos/highlight.mp4)
- [Highlight, vertical cut, 19 s](media/videos/highlight-vertical.mp4)
- [Clip 1](media/videos/clip-01.mp4) · [Clip 2](media/videos/clip-02.mp4) · [Clip 3](media/videos/clip-03.mp4) · [Clip 4](media/videos/clip-04.mp4) · [Clip 5](media/videos/clip-05.mp4) · [Clip 6](media/videos/clip-06.mp4)

## What we learned

**Each part was replaced for a reason.** The first build used an Arduino with three ultrasonic sensors, an L298 driver and an LM2596 regulator. Ultrasonic sensing was slow and wide, the L298 overheated at 2 A per channel, and the regulator could not carry the electronics. Moving to the ESP32-S3 gave a faster dual core with Wi-Fi built in, the VL53L1X gave a narrow beam and millimetre readings, the MDD10A gave 10 A per channel and ran cool, and the XL4015 gave 5 A on the 5 V rail.

**A multiplexer is not optional.** Three ToF sensors with the same fixed address cannot share a bus. The TCA9548A solved it and also kept every sensor at 3.3 V, so no level shifting was needed.

**Wiring is part of the design.** The breadboard worked but was bulky and lost jumper wires during handling. Moving the shared ground to WAGO lever connectors made the loom compact, gave one ground in and four out, and made a sensor swap a two second job at the field.

**Print the fits before printing the robot.** Three calibration coupons were printed first, with the same PETG and slicer settings: switch bores at Ø13.0, 13.2 and 13.4 mm, M3 nut pockets at 5.6, 5.8 and 6.0 mm across flats, and motor bores at Ø25.0 to Ø25.6 mm. Picking the right clearance on a coupon is much cheaper than reprinting a chassis.

**Two ways to know where the edge is.** IR alone is fast but can be fooled by a reflection. The IMU plus encoders alone drift. Using the IR as the trigger and the tracked position as the backup, with the IR correcting the position every time it sees the line, was more reliable than either on its own.

**Still open.** Sensor calibration and strategy tuning on a real ring, and a measured mass and RPM figure checked against the competition limits, are the next steps. The numbers on the poster and in the drawings are the design values.

## Team

- Jana Yasser Ibrahim
- Ahmed Tarek Sabah (team leader)
- Lojayn Ahmed Abdelmonem
- Mina Nabil Imbaby
- Sondos Abdelnasser Hesham
- Rana Walid Ramadan
- Retaj Ahmed Fawzy

## Notes

- The firmware in this repository has `REPLACE_ME` placeholders where the Wi-Fi access point password and the API token go. No real credentials are included.
- Coursework by team G11 for MSE254/365, Introduction to Mechatronics, Faculty of Engineering, MSA University, Fall 2026. Supervisor: Dr. Amgad Bayoumy.
- No licence has been chosen for this project.
