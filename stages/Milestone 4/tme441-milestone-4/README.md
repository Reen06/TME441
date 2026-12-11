# TME 441 Milestone 4 — Cleaning up the playpen

An Arduino Mega 2560 searches a 150 × 150 cm square for four April-tagged cubes. It picks up each cube, carries it to an unused slot outside the bottom edge, and flips it twice. After the fourth delivery, it returns to the bottom-left corner facing `+X`.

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

1. The robot locates itself using the corner tags, then scans in place from its launch position. If a full turn finds no eligible cube, it looks from other positions starting with the closest search station. It checks for tags between short driving legs and takes camera readings every 30° when scanning. Encoder odometry keeps the search inside the tape using an inset for the chassis and claw.
2. The first eligible cube tag the HuskyLens reports becomes the pickup waypoint. If several faces of that cube are visible, the robot shifts sideways in 5 cm steps and re-centres. It approaches to 5.5 cm using ultrasound once it sees one centred face for three consecutive readings, then backs up 16 cm and checks the view. If multiple faces are visible, it moves 16 cm right, turns left toward the cube, and reapproaches. Once the backed-up view shows one face, it shifts right 7.5 cm to align the claw and checks again before lowering it.
3. The robot carries the cube to an unused slot in the return area between home and Tag 3. After the first flip, it backs up 20 cm, centres its front ultrasonic sensor on the cube, and approaches to the same estimated starting clearance. After the second flip, it keeps the claw in position, drives forward 20 cm to reach and push the cube, and backs up 7.5 cm before raising the claw. Set `ORGANIZE_BLOCKS` to `false` to use the closest edge for each cube.
4. After both flips and the push, the robot records the cube's tag ID and starts a new scan from its current position. If it finishes a delivery too close to the tape to turn, it moves inside first. After four completed deliveries it heads to `(0, 0)` facing `+X`, with encoder tolerances of 3 cm and 3°. If the search ends early, it reports the number of completed deliveries.

## Extra credit

In `playpen_settings.h`, `ORGANIZE_BLOCKS` and `LOCALIZE_AT_START` are enabled for this field layout.

### Organized return area

Tape a 50 × 25 cm return area outside the bottom edge between home and Tag 3, from `x = 50` to `x = 100` and from `y = -25` to `y = 0`. Its centre is `(75, -12.5)` cm.

The robot maps cubes during its search. Before the first organized pickup, it takes one local scan for nearby obstacles if it has room to turn. While carrying, it checks the swept footprint against the mapped cubes and updates the map from camera readings. The robot tries unused slots in order and sets the cube down facing out of the field. The planned push is centred on one of the four slots at `(57, -12.5)`, `(69, -12.5)`, `(81, -12.5)`, or `(93, -12.5)` cm.

`RETURN_DROP_Y_OFFSET_CM` applies a −20 cm correction to the commanded drop target, so a slot at `y = -12.5` uses `y = -32.5` in the motion plan. The drop and flip tape checks use the corrected field estimate.

The search skips cubes whose tags place them in the return area and reserves any drop slots they overlap. Sonar is used on pickup and flip approaches, during the search, and on the drive home.

Measure the claw's loaded reach and how far a cube moves outward per flip. Update `CARRY_BLOCK_FORWARD_CM` and `FLIP_CUBE_FORWARD_CM` to centre the final push on each slot. The planner estimates cube travel by subtracting the final flip's reverse distance and the cube's estimated outward motion from the final forward drive. Check `CARRY_SWEEP_RADIUS_CM` against the loaded turning footprint.

### On-line localization

Put the centres of the three printed corner tags at these field coordinates and aim the signs inward. Mount them high enough for the camera to see past the cubes during a turn. Learn them as distinct IDs, then learn the cube tags with different IDs. Change `CORNER_TAG_IDS` if the camera assigns different numbers.

| Marker | Corner | Coordinates in cm |
| --- | --- | --- |
| Tag `1` | Top left | `(0, 150)` |
| Tag `2` | Top right | `(150, 150)` |
| Tag `3` | Bottom right | `(150, 0)` |
| Home | Bottom left | `(0, 0)` |

Start anywhere in the field with room to turn in place. The robot rotates to measure the three bearings, estimates its axle position and heading, and uses that field pose to initialize the cleanup. It stops if it cannot see all three tags or the bearing fit exceeds the configured error limit. The finish remains `(0, 0)` facing `+X` regardless of the launch pose. Measure the camera offsets from the drive axle and check several known poses before a combined run.

During startup, the Serial Monitor prints `Corner tag acquired` for each sighting it records. A failed scan reports the missing learned corner IDs. `Searching from current position` marks each new cube search, and `Pickup waypoint` shows the selected cube's estimated coordinates.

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

- During the corner scan and cube search, the Serial Monitor reports visible cube tags with lines such as `Tag ID 7 seen, est 28.0 cm | pickup candidate`. If a camera estimate falls outside the field during search, the robot checks that tag again and uses an in-field sonar echo within 50 cm to confirm the target. `Mapped cube ID` confirms a cube is in the obstacle map, and `Picking up tag` identifies the selected cube. To inspect a full camera frame with the robot stopped, open the calibration menu during the startup wait at 9600 baud and enter `tags`.
- Measure the radius from the axle midpoint to the farthest point of the robot with the claw homed. Check `SEARCH_FOOTPRINT_CM` and the extra waypoint clearance in `playpen_settings.h`. Verify the block size and the 11 cm horizontal distance from the drive axle to the ultrasonic sensor face. Camera range and heading coefficients are in `camera.ino`. Set `CALIBRATION_MODE` to `true` to log camera and sonar readings with the drive motors stopped.
- Try a four-cube layout with a cube by an edge, a cube by a corner, and a rotated cube. Mark each original top face so you can confirm the final orientation. Check that every cube is fully outside the tape, the robot remains inside during its sweep, and its final pose is at home.
- The software can check wheel motion during a flip. Successful gripping and physical cube orientation require visual verification. Wheel slip affects the estimated boundaries and home pose. A tilted or occluded tag can be missed.
- For the extra-credit run, measure the reported pose at several launch headings and positions. Place a cube between a pickup site and the return area so the loaded robot has to go around it. Check all four slots in one run, including that the flips leave every cube fully inside the taped return area.
