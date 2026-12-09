/* TME 441
*  Milestone 3
*
*  Find a block by its April tags, pick it up with the claw, and move it.
*
*  Builds on the Milestone 2 dead-reckoning sketch; claw.ino adds the gripper.
*
*  Starter author: Matthew Ford
*/
#include <Encoder.h>
#include <Servo.h>
#include <EEPROM.h>
#include "motor_control.h"
#include "claw_settings.h"
#include "HUSKYLENS.h"

HUSKYLENS cam;

// First run with true: print camera measurements without moving the robot.
// After calibration and safe bench testing, change to false for navigation.
const bool CALIBRATION_MODE = false;
const int CALIBRATION_TAG_ID = 1;

// After power-on or reset the robot waits this long before it moves. Send
// anything from the Serial Monitor during the wait to open claw calibration
// instead (see claw_calibration.ino); type "run" there to start the program.
const unsigned long START_DELAY_MS = 5000UL;

/* A struct groups related variables together.
*  TagPose contains the status, range, and heading of a detected tag.
*/
struct TagPose {
  int status;     // 1 = found, 0 = not found, -1 = camera/measurement error
  float range;    // [cm] Estimated range referenced to front sensor
  float heading;  // [deg] Heading relative to camera (+ = CCW)
};

// Explicit declarations avoid Arduino's automatic struct-prototype issue.
TagPose rangeAndHeadingToTag(int tag_id);
int driveToTag(int tag_id, float stop_cm);
bool driveToBox(int tag_id);
void stopDriving();
bool driveDistance(float distance_cm);
bool rotateCCW(float angle_degrees);
void initRangeSensor();
float ultrasonicRangeCM();
void initOdometry();
void updateOdometry();
void printOdometry();
void odometryDelay(unsigned long duration_ms);
bool returnToStart();
bool moveWheels(float distance_l_cm, float distance_r_cm, float max_speed_cm_s);
void initClaw();
void clawCalibration();
void clawHome();
bool moveToGrabPosition();
void pickUp();
void drop();
bool flipTest();
void checkStop();
void saveClaw();

const int BLOCK_TAG_ID = 10;  // Tag on the box face to drive up to.

/* Stop from the Serial Monitor: send anything (for example "stop") while the
*  program is running. The wheels brake at once, the claw stops where it is,
*  and claw calibration opens so any command can be typed. "run" there
*  restarts the sketch from the top, so the program begins again.
*  Called from every waiting loop: driving, delays, and claw moves.
*/
bool program_running = false;

void checkStop() {
  if (!program_running || !Serial.available()) return;
  program_running = false;
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  saveClaw();                    // Remember where the claw stopped.
  Serial.readStringUntil('\n');  // Discard the word that caused the stop.
  Serial.println(F("STOPPED."));
  clawCalibration();             // Returns when "run" is typed.
  Serial.flush();
  noInterrupts();
  asm volatile("jmp 0");         // Restart the sketch.
}

// ===================== YOUR PROGRAM: edit this =====================
// Runs once after the startup wait. Building blocks:
//   driveToBox(id)         find the tag, nudge the box square, stop 5.5 cm away
//   moveToGrabPosition()   sidestep so the claw is over the box
//   pickUp() / drop() / flipBlock() / flipTest()
//   driveDistance(cm) / rotateCCW(deg) / returnToStart()
void runProgram() {
  if (!driveToBox(BLOCK_TAG_ID)) return;
  if (!moveToGrabPosition()) return;
  flipTest();  // Pick up, put down, step back, flip.
}
// ===================================================================

int main() {
  init();

  // Initialize communication interfaces
  Serial.begin(9600);
  Serial3.begin(9600);  // HuskyLens

  initMotors();
  stopDriving();
  initRangeSensor();
  initClaw();

  // Startup wait: nothing moves yet. Any Serial input opens claw calibration.
  Serial.println(F("MILESTONE 3. Program starts in 5 s."));
  Serial.println(F("Send anything now to calibrate the claw instead."));
  unsigned long wait_start = millis();
  while (millis() - wait_start < START_DELAY_MS) {
    if (Serial.available()) { clawCalibration(); break; }
    delay(10);
  }

  // Configure HuskyLens camera
  unsigned long start_time = millis();
  while (!cam.begin(Serial3)) {
    Serial.println(F("Begin failed! Check HuskyLens Serial 9600 and wiring."));
    if (millis() - start_time >= 10000UL) {
      stopDriving();
      while (true) { delay(100); }
    }
    delay(100);
  }

  Serial.println(F("HuskyLens Connected!"));

  // Set the HuskyLens to tag recognition mode
  if (!cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION)) {
    Serial.println(F("Cannot set tag recognition mode."));
    stopDriving();
    while (true) { delay(100); }
  }
  delay(1000);

  // Calibration: record xCenter and height at known distances and angles.
  while (CALIBRATION_MODE) {
    TagPose pose = rangeAndHeadingToTag(CALIBRATION_TAG_ID);
    Serial.print(F("status=")); Serial.println(pose.status);
    Serial.print(F("ultrasonic_cm=")); Serial.println(ultrasonicRangeCM());
    delay(300);
  }

  // Define the initial axle-center position and heading as (0, 0, 0).
  initOdometry();
  program_running = true;  // From here on, Serial input stops the robot.
  clawHome();
  runProgram();
  Serial.println(F("Program finished. Send anything to open claw calibration."));

  // Stay stopped when the program ends or gives up.
  stopDriving();
  while (true) { odometryDelay(100); }
}
