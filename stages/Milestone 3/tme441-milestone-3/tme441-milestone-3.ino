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
#include "HUSKYLENS.h"

HUSKYLENS cam;

// First run with true: print camera measurements without moving the robot.
// After calibration and safe bench testing, change to false for navigation.
const bool CALIBRATION_MODE = false;
const int CALIBRATION_TAG_ID = 1;

// true: only the claw runs, set up from the Serial Monitor (see
// claw_calibration.ino). Change to false to run runProgram().
const bool CLAW_CALIBRATION_MODE = false;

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
int driveToTag(int tag_id);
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
void grabBlock();
void releaseBlock();

const int BLOCK_TAG_ID = 10;  // Tag on the box face to drive up to.

// ===================== YOUR PROGRAM: edit this =====================
// Runs once after startup when CLAW_CALIBRATION_MODE is false. Building blocks:
//   driveToTag(id)         find the tag, stop centred 5.5 cm away (1 = success)
//   moveToGrabPosition()   sidestep so the claw is over the box
//   grabBlock() / releaseBlock()
//   driveDistance(cm) / rotateCCW(deg) / returnToStart()
void runProgram() {
  if (driveToTag(BLOCK_TAG_ID) != 1) return;
  if (!moveToGrabPosition()) return;
  grabBlock();
  driveDistance(-20.0f);
  releaseBlock();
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

  // Claw calibration: needs no camera and never drives the wheels.
  if (CLAW_CALIBRATION_MODE) clawCalibration();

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
  clawHome();
  runProgram();

  // Stay stopped when the program ends or gives up.
  stopDriving();
  while (true) { odometryDelay(100); }
}
