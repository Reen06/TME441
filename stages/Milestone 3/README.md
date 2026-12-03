# Milestone 3

Find a block by its April tags, pick it up with the claw, rotate it, and drop it off.

The sketch in [tme441-milestone-3](tme441-milestone-3/) is the Milestone 2
dead-reckoning sketch plus `claw.ino` (servo claw arm + stepper hoist). The
mechanism, wiring constants, and grab sequence are described at the top of
`claw.ino`.

Status:

1. **Pick up the block** - the claw is calibrated and `test grab` works on
   the robot. Commands, functions, and edge cases are in [CLAW.md](CLAW.md).
   The robot drives to the tag, nudges the box square, sidesteps, and grabs.
   Edit `runProgram()` in the main sketch to change what the robot does.
   Known issue: with the box at about 45 degrees the nudge jams on the
   ultrasonic sensor and the box does not turn; a retry is not written yet.
2. Tip/rotate the block - not started.
3. Detect a failed rotation and retry - not started.

Later: beep 1 s before any arm movement, with single/double/triple beeps for
different meanings (needs a buzzer).
