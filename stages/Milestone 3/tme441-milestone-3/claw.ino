/*
 * claw.ino - Block gripper: ARM servo (motor A) + ASSEMBLY stepper winch (motor B).
 *
 * Side view, robot front on the left:
 *
 *                                        [counterweight]
 *     ________________ arm ________________/
 *    |                      \
 *    | L-shaped tip         (A) servo: swings the arm
 *    |              (o)------+-------.
 *   (O) gripper     front     \  tilting assembly ("assy"), pulled UP by rubber
 *       tire        tire       \________(B) bands; the stepper winch winds a
 *   .........                               string that pulls it DOWN
 *   :  box  :
 *
 * Both motors are measured from their FULLY DOWN position, because down is the
 * limit that matters (hardest grip, and nothing gets broken):
 *
 *   Arm:       0 % = fully down ... 100 % = 180 degrees up (servo maximum)
 *   Assembly:  0 rev = fully down ... claw.assy_up_revs = fully up
 *
 * Neither motor can be commanded below 0 or above its "up" setting. The up
 * settings, directions, and current positions live in EEPROM, so they survive
 * power-off. Set them in claw calibration (see claw_calibration.ino).
 *
 *   clawHome()            assembly up, arm up - use before driving
 *   grabBlock()           arm up -> assy down -> arm down (grip) -> assy up
 *                         (after moveToGrabPosition the first two are already done)
 *   releaseBlock()        assy down -> arm up -> assy up
 *   moveToGrabPosition()  sidestep from "centred on the box" to "claw over the box"
 */

// ===================== SETTINGS: adjust here =====================
// --- Wiring ---
const int ARM_SERVO_PIN = 6;
const int ASSY_PINS[4] = {24, 25, 26, 27};  // ULN2003 IN1, IN2, IN3, IN4.

// --- First-time values, used only until calibration saves its own ---
const float DEFAULT_ARM_UP_PERCENT = 30.0f;
const float DEFAULT_ASSY_UP_REVS = 0.7f;
const bool DEFAULT_ARM_REVERSED = false;
const bool DEFAULT_ASSY_REVERSED = true;

// --- Speeds ---
const float ARM_OPEN_SPEED_PERCENT_S = 50.0f;   // Arm going up.
const float ARM_CLOSE_SPEED_PERCENT_S = 50.0f;  // Arm coming down; too fast skips gear teeth.
const float ASSY_MAX_REVS_S = 0.20f;            // Cruise (28BYJ-48 stalls above ~0.25).
const float ASSY_START_REVS_S = 0.07f;          // Speed at the start and end of a move.
const float ASSY_RAMP_REVS = 0.05f;             // Distance spent speeding up / slowing down.

// --- Stepper ---
const long ASSY_STEPS_PER_REV = 2048;       // 28BYJ-48 output shaft, full-step.
const float ASSY_MAX_UP_REVS = 10.0f;       // Largest "up" setting calibration accepts.
const bool ASSY_HOLD_WHEN_STOPPED = false;  // true = keep coils on (holds harder, runs warm).

// --- Grab position, relative to "centred on the box, sensor 5.5 cm away" ---
const float GRAB_BACK_CM = 16.0f;        // Back up this far before turning.
const float GRAB_SHIFT_RIGHT_CM = 5.5f;  // Sidestep: 7.5 cm measured - 2 cm found by testing.
const float GRAB_FORWARD_CM = 0.5f;      // + = end closer to the box, - = further.

const unsigned long CLAW_SETTLE_MS = 400UL;  // Pause after each arm move.
// =================================================================

// Everything remembered across power-off.
struct ClawMemory {
  unsigned int magic;     // Marks the EEPROM as holding valid claw data.
  float arm_up_percent;   // How far the arm opens.
  float assy_up_revs;     // How far the assembly rises.
  bool arm_reversed;      // Direction flips.
  bool assy_reversed;
  float arm_percent;      // Where each motor is right now.
  long assy_steps;
};
const unsigned int CLAW_MAGIC = 0xC1A3;
ClawMemory claw;
Servo arm_servo;

void saveClaw() { EEPROM.put(0, claw); }  // Only rewrites bytes that changed.

void loadClaw() {
  EEPROM.get(0, claw);
  if (claw.magic == CLAW_MAGIC) return;
  claw = {CLAW_MAGIC, DEFAULT_ARM_UP_PERCENT, DEFAULT_ASSY_UP_REVS,
          DEFAULT_ARM_REVERSED, DEFAULT_ASSY_REVERSED, 0.0f, 0};  // Never calibrated: assume both fully down.
}

// --- Motor B: assembly winch ---
void assyCoilsOff() {
  for (int i = 0; i < 4; i++) digitalWrite(ASSY_PINS[i], LOW);
}

// Raw move by a signed step count with a speed ramp: positive = up.
// No limit check - everything except calibration should use assyTo().
void assyJog(long steps) {
  const int direction = (steps < 0) ? -1 : 1;
  const long total = abs(steps);
  const float ramp_steps = ASSY_RAMP_REVS * ASSY_STEPS_PER_REV;
  for (long done = 0; done < total; done++) {
    checkStop();
    claw.assy_steps += direction;

    // Full-step drive: two neighbouring coils on, advancing one coil per step.
    const long turn = claw.assy_reversed ? -claw.assy_steps : claw.assy_steps;
    const int phase = (int)(((turn % 4) + 4) % 4);
    for (int i = 0; i < 4; i++) {
      digitalWrite(ASSY_PINS[i], (i == phase || i == (phase + 1) % 4) ? HIGH : LOW);
    }

    // Ramp up from the start and down toward the end, like driving.ino.
    const float ramp = min(1.0f, min(done, total - done) / ramp_steps);
    const float revs_s = ASSY_START_REVS_S + ramp * (ASSY_MAX_REVS_S - ASSY_START_REVS_S);
    delayMicroseconds((unsigned int)(1000000.0f / (revs_s * ASSY_STEPS_PER_REV)));
  }
  if (!ASSY_HOLD_WHEN_STOPPED) assyCoilsOff();
  saveClaw();
  updateOdometry();
}

// Go to a height in revolutions above fully down, kept inside 0..assy_up_revs.
void assyTo(float revs) {
  revs = constrain(revs, 0.0f, claw.assy_up_revs);
  assyJog((long)(revs * ASSY_STEPS_PER_REV) - claw.assy_steps);
}

void assyUp() { assyTo(claw.assy_up_revs); }
void assyDown() { assyTo(0.0f); }

// --- Motor A: arm servo ---
// Servo angle for an arm position; 0 % and 100 % are the two ends of the servo.
int armDegrees(float percent) {
  const float degrees = 1.8f * constrain(percent, 0.0f, 100.0f);
  return (int)((claw.arm_reversed ? degrees : 180.0f - degrees) + 0.5f);
}

// Sweep to a position in percent, kept inside 0..100. On the first call the
// servo switches on at its remembered position, so it should not jump.
void armTo(float percent, float speed_percent_s) {
  percent = constrain(percent, 0.0f, 100.0f);
  const int target = armDegrees(percent);
  int degrees = armDegrees(claw.arm_percent);
  if (!arm_servo.attached()) {
    arm_servo.write(degrees);
    arm_servo.attach(ARM_SERVO_PIN);
  }
  while (degrees != target) {
    checkStop();
    degrees += (target > degrees) ? 1 : -1;
    arm_servo.write(degrees);
    claw.arm_percent = (claw.arm_reversed ? degrees : 180 - degrees) / 1.8f;
    delay((unsigned long)(1000.0f / (1.8f * speed_percent_s)));
  }
  claw.arm_percent = percent;
  saveClaw();
  odometryDelay(CLAW_SETTLE_MS);
}

void armUp() { armTo(claw.arm_up_percent, ARM_OPEN_SPEED_PERCENT_S); }
void armDown() { armTo(0.0f, ARM_CLOSE_SPEED_PERCENT_S); }  // Grip: all the way down.

// --- Setup ---
// Loads the saved settings and prepares the pins; nothing moves yet.
void initClaw() {
  loadClaw();
  for (int i = 0; i < 4; i++) pinMode(ASSY_PINS[i], OUTPUT);
  assyCoilsOff();
}

// Home state: everything up, clear of the box. Use this before driving.
void clawHome() {
  assyUp();
  armUp();
}

// --- Programs ---
/*
 * Start: robot centred on the box, ultrasonic sensor 5.5 cm from its face
 * (where driveToTag() stops). End: same heading, shifted so the claw is over
 * the box. Path: back up, turn 90 right, sidestep, turn 90 left, lower the
 * assembly with the arm still open, then drive in.
 */
bool moveToGrabPosition() {
  clawHome();
  if (!(driveDistance(-GRAB_BACK_CM) && rotateCCW(-90.0f) &&
        driveDistance(GRAB_SHIFT_RIGHT_CM) && rotateCCW(90.0f))) return false;
  assyDown();  // Down before reaching the box, so it arrives at grab height.
  return driveDistance(GRAB_BACK_CM + GRAB_FORWARD_CM);
}

// Pick the box up. The robot must already be in the grab position.
void grabBlock() {
  armUp();     // Arm clear of the box.
  assyDown();  // Winch the assembly down to the box.
  armDown();   // Hook over the box and squeeze.
  assyUp();    // Unwind; the rubber bands lift assembly and box.
}

// Put the box down and let go.
void releaseBlock() {
  assyDown();
  armUp();
  assyUp();
}
