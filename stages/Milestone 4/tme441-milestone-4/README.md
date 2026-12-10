# TME 441 Milestone 4 — Cleaning up the playpen

An Arduino Mega 2560 searches a 150 × 150 cm square for two to four April-tagged cubes. It picks up each cube, carries it to the return area outside the bottom edge, and flips it into an unused slot. After clearing the playpen, it returns to the bottom-left corner facing `+X`.

## Set up and run

1. Open `tme441-milestone-4.ino` in the Arduino IDE. The sketch folder must be named `tme441-milestone-4`. Select **Arduino Mega or Mega 2560** and the port for your board. Install Encoder by Paul Stoffregen, Servo, and the DFRobot HUSKYLENS Arduino library. EEPROM is provided by the AVR board package.
2. In the HuskyLens Tag Recognition settings, enable **Learn Multiple**. Reserve learned IDs 1–3 for the corner signs and use distinct learned IDs from 4 onward for the cubes. Put the same AprilTag on all six faces of a cube and check its ID on the camera from several sides. [DFRobot Tag Recognition guide](https://wiki.dfrobot.com/sen0305/docs/22646)
3. Mark a 150 × 150 cm square and put the three corner signs at the coordinates below. Place the robot at a random position and heading within the square with room to turn. Home is the bottom-left corner `(0, 0)`, and `+X` points along the bottom edge toward Tag 3. Mark the return area outside that edge.
4. Upload the sketch. The robot starts automatically after a five-second wait. Open the Serial Monitor at 9600 baud and send any text during that wait to enter claw calibration. Use `pos` to inspect the current positions, `test grab` to check pickup, and `flip test` to check the flip from the grab position. `run` starts the mission. During a run, any incoming text brakes the wheels and opens calibration.

### Mega wiring

| Part | Pins |
| --- | --- |
| Right drive motor | Direction 12 and 11, PWM 10 |
| Left drive motor | Direction 7 and 8, PWM 9 |
| Right encoder | 21 and 20 |
| Left encoder | 18 and 19 |
| Ultrasonic sensor | Trigger 22, echo 23 |
| HuskyLens | Serial3, TX3/RX3 on 14/15, 9600 baud |
| Arm servo | 6 |
| Stepper driver IN1–IN4 | 24–27 |

## How the cleanup works

1. The robot turns in place to locate itself using the corner tags, then drives toward the first waypoint at `(25, 25)`. It searches a five-by-five grid in a serpentine order. The waypoints are 25 cm apart, providing alternate views when a side tag is too close or too far from one waypoint. The robot checks for tags between short driving legs and takes camera readings every 30° at each waypoint. Encoder odometry keeps the search inside the tape using an inset for the chassis and claw.
2. The robot selects the first eligible cube tag the HuskyLens reports, with an estimated range of up to 150 cm. If the HuskyLens has yet to detect a block, the robot continues the sweep for a closer view. The robot centres on the selected ID, uses ultrasound to stop 5.5 cm from the cube face, and squares the cube with a short nudge when there is room. It sidesteps 7.5 cm to the right to line up the claw, then grabs and lifts the cube.
3. The robot carries the cube to an unused slot in the return area between home and Tag 3. After the first flip, it backs up 30 cm, centres its front ultrasonic sensor on the cube, and approaches to the same estimated starting clearance. It shifts back into claw alignment and repeats the flip before returning to the search area. Set `ORGANIZE_BLOCKS` to `false` to use the closest edge for each cube.
4. The robot records each completed tag ID so it can ignore cubes it has already moved. It checks the full grid again after a removal. It returns home after a clear pass or four removals. The return targets `(0, 0)` facing `+X`, with encoder tolerances of 3 cm and 3°. A clear pass with fewer than two removals is reported as incomplete.

## Extra credit

In `playpen_settings.h`, `ORGANIZE_BLOCKS` and `LOCALIZE_AT_START` are enabled for this field layout.

### Organized return area

Tape a 60 × 30 cm return area outside the bottom edge between home and Tag 3, from `x = 45` to `x = 105` and from `y = -30` to `y = 0`. Its centre is `(75, -15)` cm.

The robot maps cubes during its search. Before the first organized pickup, it takes one local scan for nearby obstacles if it has room to turn. While carrying, it checks the swept footprint against the mapped cubes and updates the map from camera readings. An unexpected in-field sonar echo beyond the held cube can stop the drive and trigger replanning. The robot tries unused slots in order and sets the cube down facing out of the field. The four target centres after both flips are `(54, -15)`, `(68, -15)`, `(82, -15)`, and `(96, -15)` cm.

The search skips cubes whose tags place them in the return area and reserves any drop slots they overlap. Sonar echoes projected into this area are ignored during the playpen search and the drive home.

Measure the claw's loaded reach and how far a cube moves outward per flip. Update `CARRY_BLOCK_FORWARD_CM` and `FLIP_CUBE_FORWARD_CM` to centre the flipped cubes in their slots. Check `CARRY_SWEEP_RADIUS_CM` against the loaded turning footprint. Verify `CARRY_SELF_ECHO_CM` with a cube in the claw. A cube in the sonar beam can hide an obstacle behind it, so the pre-pickup map and camera updates matter during the carry.

### On-line localization

Put the centres of the three printed corner tags at these field coordinates and aim the signs inward. Mount them high enough for the camera to see past the cubes during a turn. Learn them as distinct IDs, then learn the cube tags with different IDs. Change `CORNER_TAG_IDS` if the camera assigns different numbers.

| Marker | Corner | Coordinates in cm |
| --- | --- | --- |
| Tag `1` | Top left | `(0, 150)` |
| Tag `2` | Top right | `(150, 150)` |
| Tag `3` | Bottom right | `(150, 0)` |
| Home | Bottom left | `(0, 0)` |

Start anywhere in the field with room to turn in place. The robot rotates to measure the three bearings, estimates its axle position and heading, and uses that field pose to initialize the cleanup. It stops if it cannot see all three tags or the bearing fit exceeds the configured error limit. The finish remains `(0, 0)` facing `+X` regardless of the launch pose. Measure the camera offsets from the drive axle and check several known poses before a combined run.

During startup, the Serial Monitor prints `Corner tag acquired` for each sighting it records. A failed scan reports the missing learned corner IDs. `Search waypoint` marks the start of the cube search.

Verify that the corner tags can all be read from the launch point. An opposite corner can be about 2 m away. If the corner tags also have a 40 cm read limit, set `LOCALIZE_AT_START` to `false` and start at `(0, 0)` facing `+X`. The robot reserves corner IDs for the signs in either mode.

## Code layout

| File | Role |
| --- | --- |
| `tme441-milestone-4.ino` | Startup, calibration entry, Serial stop, and mission status |
| `playpen.ino`, `playpen_settings.h` | Coverage, boundary checks, nearest-edge delivery, and field dimensions |
| `return_area.ino` | Cube map, collision checks, carrying routes, and return slots |
| `localization.ino` | Corner tag scan and field pose estimation |
| `camera.ino`, `navigation.ino`, `sensors.ino` | AprilTag selection, alignment and approach, and ultrasonic measurements |
| `driving.ino`, `motor_control.h`, `odometry.ino` | Wheel control, encoder motion, pose estimation, and return home |
| `claw.ino`, `claw_settings.h`, `claw_calibration.ino` | Pickup, release, flip, and calibration commands |

## Verify on the floor

- During the corner scan and cube search, the Serial Monitor reports visible cube tags with lines such as `Tag ID 7 seen, est 28.0 cm | pickup candidate`. It also reports unlearned IDs and reasons a visible cube may be skipped. `Mapped cube ID` confirms a cube is in the obstacle map, and `Picking up tag` identifies the selected cube. To inspect a full camera frame with the robot stopped, open the calibration menu during the startup wait at 9600 baud and enter `tags`.
- Measure the radius from the axle midpoint to the farthest point of the robot with the claw homed. Check `SEARCH_FOOTPRINT_CM` and the extra waypoint clearance in `playpen_settings.h`. Verify the block size and the 11 cm horizontal distance from the drive axle to the ultrasonic sensor face. Camera range and heading coefficients are in `camera.ino`. Set `CALIBRATION_MODE` to `true` to log camera and sonar readings with the drive motors stopped.
- Try layouts with two, three, and four cubes, including a cube by an edge, a cube by a corner, and a rotated cube. Mark each original top face so you can confirm it ends facing down. Check that every cube is fully outside the tape, the robot remains inside during its sweep, and its final pose matches the starting mark.
- The software can check wheel motion during a flip. Successful gripping and physical cube orientation require visual verification. Wheel slip affects the estimated boundaries and home pose. A tilted or occluded tag can be missed, and a cube at about 45° can catch on the existing narrow bumper during the nudge.
- For the extra-credit run, measure the reported pose at several launch headings and positions. Place a cube between a pickup site and the return area so the loaded robot has to go around it. Check all four slots in one run, including that the flips leave every cube fully inside the taped return area.
