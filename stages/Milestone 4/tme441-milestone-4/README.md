# TME 441 Milestone 4 — Cleaning up the playpen

An Arduino Mega 2560 searches a 150 × 150 cm field for four April-tagged cubes. It carries each cube to a slot outside the bottom edge, flips it twice, and pushes it into the return area. After the fourth delivery, the robot returns to `(0, 0)` facing `+X`.

## Field setup

Mark the bottom-left corner as home. The `+X` axis runs along the bottom edge toward Tag 3, and `+Y` runs up the left edge toward Tag 1. Mount the three corner signs facing into the field at a height the HuskyLens can see over the cubes.

| Marker | Location | Coordinates (cm) |
| --- | --- | --- |
| Home | Bottom left | `(0, 0)` |
| Tag `1` | Top left | `(0, 150)` |
| Tag `2` | Top right | `(150, 150)` |
| Tag `3` | Bottom right | `(150, 0)` |

Tape a 50 × 25 cm return area outside the bottom edge, with `x = 50` to `100 cm` and `y = -25` to `0 cm`. The robot tries unused slots from left to right. It plans the final push around the centre of the selected slot.

| Slot | Centre (cm) |
| --- | --- |
| 1 | `(57, -12.5)` |
| 2 | `(69, -12.5)` |
| 3 | `(81, -12.5)` |
| 4 | `(93, -12.5)` |

## Upload and start

1. Open `tme441-milestone-4.ino` in a folder named `tme441-milestone-4`. In the Arduino IDE, select **Arduino Mega or Mega 2560** and the board's port. Install Encoder by Paul Stoffregen, Servo, and DFRobot HUSKYLENS. EEPROM comes with the Arduino AVR board package.
2. Set the HuskyLens to **Tag Recognition** and enable **Learn Multiple**. Learn the corner signs as IDs 1–3 and give each cube a distinct learned ID in the 4–12 range used for this setup. Put the same AprilTag on all six faces of each cube and verify the camera reports the same ID from several sides. [DFRobot Tag Recognition guide](https://wiki.dfrobot.com/sen0305/docs/22646)
3. Place the four cubes inside the field and start the robot at a random position and heading with room to turn. With `LOCALIZE_AT_START` enabled, the robot uses bearings to all three corner tags to estimate its position and heading. For a run with `LOCALIZE_AT_START` disabled, place the robot at home facing `+X`.
4. Upload the sketch. The mission starts after five seconds. To open claw calibration, send any text in the Serial Monitor at 9600 baud during that window. Enter `run` to start from calibration. Sending text during a run brakes the drive motors and opens calibration.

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

## Cleanup sequence

1. **Search.** After localization, the robot scans where it was placed. It checks the camera every 30° during the turn. If the scan finds no eligible cube, the robot checks other locations in the field, starting with the nearest search station. It uses encoder odometry to stay inside the tape while searching.
2. **Select a cube.** The first eligible cube tag becomes the pickup waypoint. The search skips handled IDs and checks whether a detection belongs to the return area. If the camera estimates that a new cube is outside the field, the robot aims the ultrasonic sensor toward the tag and can accept an echo within 50 cm that places the cube inside the field. Camera detection distance depends on whether the HuskyLens can read the tag.
3. **Align and pick up.** The robot shifts sideways to centre one face and waits for three consecutive centred single-face readings. It uses the ultrasonic sensor to stop 5.5 cm from the cube's face, then backs up 16 cm and checks again. If several faces are visible, it moves 16 cm right, turns back toward the cube, and reapproaches. Once it has a single-face view from the backed-up position, it shifts right 7.5 cm to line up the claw and checks the view before lowering it.
4. **Carry and flip.** The robot uses the cube map to check the loaded path to an unused slot. After releasing the cube, it flips it once, backs up 20 cm, and uses the ultrasonic sensor to reapproach for the second flip. With the claw still down after the second flip, the robot drives forward 20 cm to push the cube, then backs up 7.5 cm before raising the claw.
5. **Repeat and return.** After the flips and push, the robot records the cube's ID and starts a new search from its current position. After four completed deliveries it returns home facing `+X`, with encoder tolerances of 3 cm and 3°. If the search ends early, the Serial Monitor reports the number of completed deliveries.

`ORGANIZE_BLOCKS` enables the four return slots. Set it to `false` in `playpen_settings.h` to deliver each cube at its closest field edge.

## Calibration and floor checks

- In claw calibration, `pos` shows actuator positions and `tags` prints the current camera frame. `test grab` exercises pickup and `flip test` exercises flipping with wheel motion. `CALIBRATION_MODE` logs camera and ultrasonic readings with the drive motors stopped.
- `Corner tag acquired` identifies the signs recorded during localization. A failed scan lists the missing IDs. `Pickup waypoint` shows the chosen target coordinates, `Picking up tag` identifies the cube, and `Return area slot` reports its assigned slot.
- Verify the 11 cm horizontal distance from the drive axle to the ultrasonic sensor face. Check `SEARCH_FOOTPRINT_CM` against the robot's turning footprint with the claw raised and `CARRY_SWEEP_RADIUS_CM` with a cube held. The slot planner uses the loaded claw reach and expected cube movement per flip, set by `CARRY_BLOCK_FORWARD_CM` and `FLIP_CUBE_FORWARD_CM`.
- On the floor, mark the original top of each cube and verify the flips visually. Run all four deliveries and check that each cube fits fully inside the return tape and that the robot finishes at home. Repeat from different launch poses to check localization.

## Code layout

| File | Role |
| --- | --- |
| `tme441-milestone-4.ino` | Startup, calibration entry, Serial stop, and mission status |
| `playpen.ino`, `playpen_settings.h` | Search, field boundaries, and nearest-edge delivery |
| `return_area.ino` | Cube map, carrying routes, collision checks, and return slots |
| `localization.ino` | Corner-tag scans and field pose estimation |
| `camera.ino`, `navigation.ino`, `sensors.ino` | Tag selection, approach, and ultrasonic measurements |
| `driving.ino`, `motor_control.h`, `odometry.ino` | Wheel control, encoder motion, pose tracking, and return home |
| `claw.ino`, `claw_settings.h`, `claw_calibration.ino` | Pickup, release, flipping, and claw calibration |
