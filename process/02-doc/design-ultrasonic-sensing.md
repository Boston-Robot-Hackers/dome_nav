# Design note: ultrasonic sensors (parked)

Date: 2026-11-27

Status: **parked**. Nothing filed, nothing bought. It came from a brainstorm on
extra sensors.

## Decision

**Not a first thing to try.** Its main value rests on an unverified premise:
that glass, mirrors or black surfaces cause our stubborn frontiers.

**Revive it when:** the exploration proposal's stage A per-goal report, or a
look at real maps, shows failed frontiers clustering at windows, glass doors
or mirrors.

Without that, sonar mostly covers the low blind band (below the lidar plane,
about 0.175 m per the URDF). A low second lidar or F37 covers that better.

## Why sonar at all

Sound reflects off glass, mirrors and black surfaces, where the lidar gets no
return or a false one. Possible uses:

- **Close dropout frontiers.** At a stubborn frontier, turn to face it from
  within about 3 m and ping it. A surface at the frontier's distance means it
  is a wall the lidar can't see, so park or close it with an "acoustic wall"
  reason (proposal stage D, F28).
- **Detect mirrors.** The sonar reports a surface near while the lidar reports
  free space far, on the same bearing.
- **Cover the low band** in the local costmap, via
  `nav2_costmap_2d::RangeSensorLayer`.
- **Maybe clear the I17 phantom.** The range layer clears cells inside the
  cone. Speculative.

## Weaknesses

- Smooth surfaces at shallow angles (beyond about 30–45°) bounce the sound away
  and read empty. That's why the robot should face the gap squarely.
- Soft surfaces absorb the sound; the wide cone (15–30°) blurs the angle; a
  minimum range of 2–20 cm; neighbouring sensors interfere unless fired in
  sequence; floor echoes when mounted low.
- Range is about 3–5 m, against the lidar's 10 m.

## Hardware plan

DOME's base is the Waveshare General Driver (ESP32) running linorobot2
micro-ROS firmware. **Leave it alone.** It runs motor PID and odometry, its
micro-ROS publisher limits are fixed at build time, and its free GPIOs are
scarce.

- **Experiment:** a separate cheap microcontroller (an ESP32 dev board or a
  Pico) on USB, running a plain Arduino sketch that prints distances over
  serial.
- **If kept:** promote it to micro-ROS, or a serial-to-ROS node publishing
  `sensor_msgs/Range`, still on its own board.
- **Alternative:** I²C sonars (SRF02/SRF08 class) on the Waveshare board's I²C
  bus. That bus is shared with the IMU and INA219, so check for address
  clashes, use non-blocking reads, and re-test odometry afterwards.
- **Electrical:** the HC-SR04 echo pin outputs 5 V, which is unsafe on ESP32
  pins. Use a voltage divider, or a 3.3 V-capable part (RCWL-1601, US-100,
  MaxBotix).

## The cheap first test

1. One sensor on the separate microcontroller, facing forward on the robot.
2. Face a glass door, a mirror, a black surface and a plain wall, at a few
   distances and angles.
3. Log the sonar next to the lidar's reading on the same bearing.

That shows whether sonar sees our glass reliably, and at what angles.
