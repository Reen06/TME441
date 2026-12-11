/*
 * claw_settings.h - every claw number in one place.
 *
 * To change something for good: edit the number here, save, upload.
 *
 * The numbers marked LIVE can also be changed from the Serial Monitor to try
 * a value quickly (see claw_calibration.ino). A live change lasts until the
 * next restart; `pos` prints the current values so you can copy them here.
 *
 * Both motors are measured from FULLY DOWN:
 *   Arm:       0 % = fully closed (down) ... 100 % = 180 degrees open
 *   Assembly:  0 rev = fully down ... ASSY_UP_REVS = fully up
 */

// ---------------- Limits (LIVE: `arm 40`, `assy 0.7`) ----------------
float ARM_OPEN_PERCENT = 100.0f;  // Where "open" puts the arm.
float ASSY_UP_REVS = 0.7f;        // Where "up" puts the assembly; also the highest allowed.

// ---------------- Flip: tip the box over (LIVE: `flip arm start 30` ...) ----------------
// Both motors start together; each goes from its start to its end in its own time.
float FLIP_ARM_START = 55.0f;     // [%]   arm position when the flip begins
float FLIP_ARM_END = 0.0f;        // [%]   arm position when the flip ends
float FLIP_ARM_TIME = 2.0f;       // [s]   how long the arm takes
float FLIP_ASSY_START = 0.0f;     // [rev] assembly height when the flip begins
float FLIP_ASSY_END = 0.5f;       // [rev] assembly height when the flip ends
float FLIP_STEP_BACK_CM = 9.5f;   // [cm]  backup after the drop, before the flip (LIVE: `fstep 9.5`).
float FLIP_STEP_TURN_DEG = 2.0f;   // [deg] flip test: after stepping back, turn this much CCW to undo the drift (LIVE: `fturn 5`)
float FLIP_BACK_AT = 60.0f;       // [%]   how far through the arm's move the robot starts backing up
float FLIP_BACK_CM = 5.0f;        // [cm]  how far the robot backs up during the flip (0 = stay put)
float FLIP_ASSY_TIME = 0.5f;      // [s]   how long the assembly takes
const int FLIPS_PER_DROP = 2;
const float FLIP_CUBE_FORWARD_CM = 2.0f;  // Estimated outward travel of the cube per flip.
const float FLIP_REAPPROACH_BACK_CM = 20.0f;  // Extra backup before ranging the cube for the next flip.
const float FLIP_FINAL_PUSH_CM = 20.0f;  // Forward travel with the claw after the final flip.
const float FLIP_FINAL_BACK_CM = 7.5f;   // Reverse travel before raising the claw.

// ---------------- Directions ----------------
// Change to the opposite value if a motor moves the wrong way, then re-zero.
const bool ARM_INVERTED = false;
const bool ASSY_INVERTED = true;

// ---------------- Speeds ----------------
const float FLIP_BACK_SPEED_CM_S = 5.0f;        // Wheel speed for backing and the final push.
const unsigned long FLIP_BACK_TIMEOUT_MS = 3000UL;  // Give up backing after this long (stuck wheels).
const float ARM_OPEN_SPEED_PERCENT_S = 50.0f;   // Arm going up.
const float ARM_CLOSE_SPEED_PERCENT_S = 50.0f;  // Arm coming down; too fast skips gear teeth.
const float ARM_MAX_SPEED_PERCENT_S = 150.0f;   // Fastest the arm may go in a sync or flip.
const float ASSY_MAX_REVS_S = 0.20f;            // Assembly top speed. The stepper's hard limit:
                                                // above about 0.25-0.30 it stalls and loses position.
const float ASSY_START_REVS_S = 0.07f;          // Assembly speed at the start and end of a move.
const float ASSY_RAMP_REVS = 0.05f;             // Distance spent speeding up / slowing down.
const float SYNC_RAMP = 0.15f;                  // Sync and flip: share of the time spent ramping
                                                // up, and again ramping down (0.05 to 0.5).

// ---------------- Grab position ----------------
// Relative to the centred approach at BOX_STOP_CM in navigation.ino.
const float GRAB_BACK_CM = 16.0f;        // Back up this far before turning.
const float GRAB_SHIFT_RIGHT_CM = 7.5f;  // Claw is this far left of the camera, so sidestep right.
const float GRAB_FORWARD_CM = 0.5f;      // + = end closer to the box, - = further.
const float GRAB_TWO_FACE_SHIFT_RIGHT_CM = 16.0f;  // Rightward move when two faces appear after backing up.
const float GRAB_VIEW_RETRY_STEP_CM = 5.0f;  // Change of camera viewpoint before retrying claw alignment.
const int MAX_GRAB_VIEW_ATTEMPTS = 6;

// ---------------- Wiring and hardware ----------------
const int ARM_SERVO_PIN = 6;
const int ASSY_PINS[4] = {24, 25, 26, 27};   // ULN2003 IN1, IN2, IN3, IN4.
const long ASSY_STEPS_PER_REV = 2048;        // 28BYJ-48 output shaft, full-step.
const float ASSY_MAX_UP_REVS = 10.0f;        // Largest `assy` value the Serial Monitor accepts.
const bool ASSY_HOLD_WHEN_STOPPED = false;   // true = keep the stepper powered when stopped.
const unsigned long CLAW_SETTLE_MS = 400UL;  // Pause after each arm move.
