# Milestone 3 testing and tuning log

A record of every test run on the robot, what we saw, and what we changed
because of it. It is the source material for the report. The short list
comes first; the full log follows in the order things happened.

How to read it:

- "Observed" is what was seen on the real robot during testing.
- "Change" is what was altered in response.
- Items marked **[fill in]** are details that were not written down at the
  time and need adding from memory or by re-measuring.
- Add a new entry at the bottom for every new test.

## Short list

**Claw**

- The claw has no sensors, so the first job was giving it a known zero. We
  set both motors fully down by hand, told the robot "this is zero", and
  measure everything upward from there.
- The winch motor turned the wrong way on the first test. We reversed its
  direction in software.
- Asking the winch to go below zero still drove it into its end stop. We
  made zero a hard limit.
- The arm closed so fast that the Lego gears skipped a tooth under load. We
  cut the closing speed from 250 %/s to 50 %/s and the skipping stopped.
- By trying values from the Serial Monitor we found the assembly needs to
  rise 0.7 revolutions to lift the box clear.
- Picking up a hand-placed box then worked on the first full test.

**Getting the robot to the box**

- Picking up worked; the problem was positioning the robot once it had
  found the box. The claw is off to the robot's left, so after centring on
  the tag the robot has to sidestep.
- The first sidestep was a diagonal and was not clean. We changed it to
  back up, turn 90 degrees, drive sideways, turn back 90 degrees, drive in.
- A single number sets how far the robot shifts sideways. The measured
  7.5 cm put the claw 2 cm too far right, so testing brought it to 5.5 cm.
- The claw was 0.5 cm short of the box when it closed. We added 0.5 cm to
  the final drive-in.
- The assembly was coming down too late. We made it lower before the robot
  drives the last stretch to the box.

**Squaring the box**

- The robot was not arriving perpendicular to the box face.
- First try: use the camera to measure how skewed the tag looks and circle
  round the box. On the robot it circled, lost sight of the tag, and gave up.
- Second try: push the box 3 cm so it turns flat against the robot. This
  works for small angles. At about 45 degrees the box corner catches on the
  ultrasonic sensor and does not turn. Still open; likely needs a flat bar.

**Camera**

- Between about 7.5 and 17.5 cm the camera also sees the tag on top of the
  box. The robot now backs out of that range before looking.
- At 5 cm the camera cannot see the box at all. Still open.

**Flipping the box**

- To flip, the arm has to push down while the assembly rises, so we wrote a
  move that runs both motors at once with a separate time for each.
- The winch motor cannot go as fast as we asked: 0.5 revolutions in 0.5 s
  came out at about 2 s. That is the motor's limit, so it runs flat out.
- The flip works better if the robot backs up while the arm is pushing. We
  added that and tuned when it starts and how far.
- The robot drifts clockwise when it backs up before the flip. We added a
  small counter-clockwise turn and tuned it to 2 degrees.
- With the tuned numbers, pick up, put down, step back, and flip works from
  a hand-placed start.

**Tools and workflow**

- The VS Code upload button kept sending the old Milestone 2 program. We
  added an upload task that asks which program to send.
- The robot drove off the moment the Serial Monitor connected. We added a
  5 second wait at startup and a `stop` command.
- Retyping long commands to change one number was slow. We moved every
  claw number into one settings file, with short commands for quick tries.

## Tuned values and how each was found

| Setting | First value | Final value | How the final value was found |
|---|---|---|---|
| Assembly direction | not inverted | inverted | `nudge 0.05` moved it the wrong way |
| Assembly up height | 0.5 rev | 0.7 rev | Tried heights with `assy N` and `test assy` |
| Arm open position | 30 % | 100 % | **[fill in]** how 100 % was chosen |
| Arm closing speed | 250 %/s | 50 %/s | Gears skipped a tooth at 250 |
| Stop distance from box | 10 cm | 5.5 cm | Measured on the robot |
| Sidestep distance | 7.5 cm | 5.5 cm | 7.5 cm (measured offset) overshot by 2 cm |
| Final drive-in extra | 0 cm | 0.5 cm | Claw was 0.5 cm short when closing |
| Sidestep back-up | 13 cm | 16 cm | Needed "a tad more" room before turning |
| Sensor face to wheel axle | 10 cm (guess) | 11 cm | Measured on the robot |
| Camera blind range | none | 7.5 to 17.5 cm | Distances at which the top tag was picked up |
| Flip: arm start | 30 % | 55 % | Tried 65, then 55, with `flip` |
| Flip: arm end, time | 0 %, 2 s | 0 %, 2 s | Unchanged |
| Flip: assembly end | 0.5 rev | 0.5 rev | Unchanged |
| Flip: assembly time | 2 s | 0.5 s | Set below the motor's limit so it runs flat out |
| Flip: back-up during flip | 2 cm at 70 % | 5 cm at 60 % | Tried with `flip back cm` and `flip back at` |
| Flip: step back before flip | 12 cm | 11 cm | Tried with `fstep` |
| Flip: turn after step back | 5 deg | 2 deg | Tried with `fturn` |

## Full log

### Day 1: 2 December 2026

#### 1. Starting point

- The robot already found April tags with the HuskyLens camera and drove to
  them (Milestone 2), using wheel encoders for distance and an ultrasonic
  sensor for the last stretch.
- New hardware: a Lego claw mounted on the front left. A servo (motor A)
  swings an L-shaped arm with rubber tires as grippers. A stepper motor
  (motor B) works as a winch that pulls the whole arm assembly down against
  rubber bands; releasing it lets the bands lift the assembly.
- Goals set: (1) pick the box up, (2) tip the box over, (3) detect a failed
  tip and retry.
- Measurements taken on the robot: the claw's centre is 7.5 cm left of the
  robot's centre line. The robot should stop with the ultrasonic sensor
  5.5 cm from the box face before repositioning.
- Wiring confirmed: servo signal on pin 6, stepper driver on pins 24 to 27.

#### 2. Claw calibration method

- First version: jog each motor from the Serial Monitor and type the
  resulting angles and step counts into the code.
- We replaced that before using it. New method: put both motors at their
  fully-down limit by hand, declare that zero, and measure upward. The arm
  is in percent (0 % down, 100 % = 180 degrees), the assembly in
  revolutions.
- Reason: how far up either one goes is not critical, but fully down is.
  It gives the hardest grip and it is where parts would break.

#### 3. Upload problems

- Observed: after uploading from VS Code the robot hunted for a tag and
  ignored claw commands, and the Serial Monitor had switched to 115200 baud.
- Cause: the editor's upload button was tied to the Milestone 2 folder and
  sent that program.
- Also observed: uploads failed whenever the Serial Monitor was open,
  because only one program can use the USB port.
- Change: added an upload task that asks which program to send. Rule
  adopted: stop the monitor before every upload.

#### 4. First claw tests

Each test was run from the Serial Monitor with the wheels lifted.

| Test | Observed | Change |
|---|---|---|
| `nudge 0.05` to check the winch direction | Moved the wrong way | Direction inverted |
| `nudge -0.05` at zero | Still tried to drive past the bottom limit | Nudge now stops at zero |
| `test arm` | Worked, but far too fast on the way down. Fine on the way up. With any resistance the gears skipped a tooth. | Closing speed 250 to 50 %/s |
| `assy N` then `test assy` | 0.7 rev is a good up height | Up height set to 0.7 rev |
| `test grab` (box placed by hand) | Worked | Changed to finish with the assembly up |
| `close 20`, `down` with a number | Did nothing; only `open 50` worked | Added so either word takes a number |

Also added on request: `open`, `close`, `up`, `down`, `rise`, `fall`,
`pos`, `release`, and `lock`.

Result: all claw commands confirmed working. Goal 1's claw part done.

#### 5. First drive to the box

- Setup: tag ID set to 10. Robot placed on the floor facing the box.
- Observed: the robot found the tag, drove to it, sidestepped, and grabbed.
  The sidestep was not clean, and the robot was not perpendicular to the
  box face, so it did not come at the box straight.
- Change to the sidestep: from a 30 degree diagonal to back up, turn
  90 degrees right, drive sideways, turn 90 degrees left, drive in. Back-up
  distance raised from 13 to 16 cm.

#### 6. Sidestep distance

- Observed: with the measured 7.5 cm sidestep the claw ended 2 cm too far
  to the right of the box.
- Change: sidestep reduced to 5.5 cm.
- Note for the report: this was first reported the wrong way round and the
  value was briefly set to 9.5 cm before being corrected. 9.5 cm was never
  run on the robot.

#### 7. Squaring attempt 1: camera

- Idea: a square tag seen from the side looks narrower, so the ratio of
  its width to its height gives the skew angle. The robot stops 30 cm out,
  measures the skew, and circles round the box by that angle.
- Known weakness going in: the camera cannot tell which side it is on.
- Observed: the robot found the tag, drove to it, and tried to adjust.
  After the adjustment it was a little too close, could no longer see the
  tag, searched, did not find it, and stopped.
- Diagnosis: circling the full angle in the wrong direction doubles the
  skew and the tag becomes unreadable.
- A second version was written (stand off 40 cm, small first step, undo a
  step that loses the tag). **It was never run on the robot**, because we
  switched approach.

#### 8. Squaring attempt 2: nudge

- Idea: push the box a few centimetres with the front of the robot. A box
  pushed by a flat surface turns until its face lies flat against it.
- Sequence: stop 5.5 cm away, push 3 cm, back off 35 cm, find the tag
  again, re-centre, drive back to 5.5 cm.
- Observed: works for moderate angles. With the box at about 45 degrees
  the corner catches on the ultrasonic sensor, which is the only thing
  touching the box, and the box does not turn.
- Observed: after backing off, the robot was not always centred on the box.
- Observed: the sidestep position was "pretty good". The claw needed to be
  0.5 cm closer before closing, and the assembly needed to come down before
  the robot approached the box.
- Changes: final drive-in extended by 0.5 cm. The assembly now lowers
  after the sidestep and before the drive-in.
- Not fixed: the 45 degree jam. Left as a known issue.

#### 9. Other measurements and fixes that day

- Measured the ultrasonic sensor face to the wheel axle: about 11 cm.
- Observed: when close, the camera sometimes picks up the tag on top of
  the box. Measured range: about 7.5 to 17.5 cm from the sensor.
  Change: the robot backs out of that range before using the camera.
- Added a `stop` command: any text sent while the program runs brakes the
  wheels and opens the command menu.
- Added a 5 second wait at startup, because the robot drove off as soon as
  the Serial Monitor connected (connecting restarts the board).

### Day 2: 7 December 2026

#### 10. New limitation found

- Observed: the camera cannot see the box at 5 cm. The requirement is to
  work from 5 to 50 cm, so a start that close needs the ultrasonic sensor.
  Not yet handled.

#### 11. Servo stopped responding

- Observed: after using `release` and `lock` to recalibrate, the arm servo
  did not respond.
- Things considered: `lock` drives the servo to its own end stop, so if
  the arm reaches its mechanical bottom first the servo stalls against it;
  a loose plug; a slipped gear.
- Resolved on the robot. **[fill in]** what the cause was and what fixed it.

#### 12. Moving both motors at once

- Need: to flip the box the arm pushes down on the box edge while the
  assembly rises, so both motors must move together with controlled speed.
- Built: a combined move where both motors start together and each has its
  own time. Commands `sync` and `flip`.
- Observed: the first `flip` did nothing. The new program had not reached
  the robot because the Serial Monitor was holding the port during upload.

#### 13. Settings file

- Problem: changing one flip number meant retyping a whole command.
- Change: every claw number moved into `claw_settings.h`. Short commands
  (`flip arm start 55`, `fstep 11`, ...) change one number until the next
  restart; `pos` prints the current values to copy into the file.

#### 14. Winch speed limit

- Test: flip with the assembly time set to 0.5 s for a 0.5 rev move.
- Observed: it took about 2 s.
- Cause: the 28BYJ-48 stepper tops out at roughly 0.25 to 0.30 rev/s.
- Change: the speed curve was changed from a gentle S-curve to short ramps
  with steady top speed, which costs less time. The assembly time was left
  at 0.5 s so the motor simply runs as fast as it can.
- Not possible in software: actually reaching 0.5 s. That would need a
  larger winch spool or a faster motor.

#### 15. Flip tuning

All tuned from the Serial Monitor with the box in place.

| What was tuned | Values tried | Kept |
|---|---|---|
| Arm start position | 30, 65, 55 % | 55 % |
| Back-up during the flip: distance | 2, 5 cm | 5 cm |
| Back-up during the flip: start point | 70, 60 % of the arm's move | 60 % |
| Step back between drop and flip | 12, 11 cm | 11 cm |
| Turn after the step back | 5, 2 degrees CCW | 2 degrees |

- Added during tuning: the robot backs up while the arm pushes, because
  the flip needed the robot to move away as the box tips.
- Observed: when backing up before the flip the robot also turns slightly
  clockwise. Change: a small counter-clockwise turn after the step back.
- Test sequence (`flip test`): pick up, put straight back down, step back,
  turn, flip.
- Result: works with the values above. **[fill in]** how many times in a
  row it succeeded, and what a failed flip looked like.

## Open problems

- Box at about 45 degrees jams on the sensor during the nudge.
- No check that the nudge actually squared the box.
- After the nudge the robot makes a second full approach before the
  sidestep, which wastes time.
- With the box turned, the camera sees two faces and two tags; the code
  only follows tag 10.
- The camera cannot see the box at 5 cm.
- The full program (drive to the box, then flip) has not been run end to
  end. The flip has only been tested from a hand-placed start.
- No detection of a failed flip, and no retry.
- The stop command, the camera blind-range check, and the second camera
  squaring design were written but not confirmed on the robot.
