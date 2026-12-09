/* TME 441
*  Milestone 4
*
*  Find the April-tagged blocks, carry them outside the playpen, and flip them.
*
*  Starter author: Matthew Ford
*/
#include <Encoder.h>
#include <Servo.h>
#include <EEPROM.h>
#include "motor_control.h"
#include "claw_settings.h"
#include "HUSKYLENS.h"
#include "playpen_settings.h"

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
  int id;         // HuskyLens learned ID
  float range;    // [cm] Estimated range referenced to front sensor
  float heading;  // [deg] Heading relative to camera (+ = CCW)
};

enum SearchResult { SEARCH_CLEAR, SEARCH_FOUND, SEARCH_BLOCKED, SEARCH_FAULT };

// The closest edge, expressed as its outward heading [rad] and distance [cm].
struct DropRoute {
  float heading;
  float distance;
};

// Explicit declarations avoid Arduino's automatic struct-prototype issue.
TagPose measureTag(const HUSKYLENSResult &result);
TagPose rangeAndHeadingToTag(int tag_id);
TagPose findPlaypenTag(const int *removed_ids, int removed_count);
SearchResult scanForBlocks(const int *removed_ids, int removed_count, TagPose &tag, bool survey_only);
SearchResult searchStation(float x, float y, const int *removed_ids, int removed_count,
                           TagPose &tag, bool survey_only);
DropRoute nearestEdge(float x, float y);
bool runPlaypen();
bool driveToBox(int tag_id);
void stopDriving();
bool driveDistance(float distance_cm);
bool rotateCCW(float angle_degrees);
void initRangeSensor();
float ultrasonicRangeCM();
void initOdometry();
void setOdometry(float x, float y, float heading_rad);
void updateOdometry();
void printOdometry();
void odometryDelay(unsigned long duration_ms);
bool returnToStart();
bool faceHeading(float desired_rad);
bool faceHeadingWithin(float desired_rad, float tolerance_deg);
float wrapRadians(float a);
bool insidePlaypen(float x, float y, float inset_cm);
float distanceToEdge(float x, float y, float heading_rad, float inset_cm);
bool moveWheels(float distance_l_cm, float distance_r_cm, float max_speed_cm_s);
void initClaw();
void clawCalibration();
void clawHome();
bool moveToGrabPosition();
void pickUp();
void drop();
bool flipDroppedBlock();
bool flipBlock();
bool syncMoveBack(float arm_percent, float arm_seconds, float assy_revs,
                  float assy_seconds, float back_at, float back_cm);
bool flipTest();
void checkStop();
void saveClaw();
bool localizeFromCorners();
bool isCornerTag(int tag_id);
void rememberBlock(int id, float x, float y, float range_cm);
void forgetBlock(int id);
int blockClosestToReturnLanes();
bool deliverToReturnArea(const int *removed_ids, int removed_count);
bool carryingObstacleDetected();

extern float robot_x;
extern float robot_y;
extern float robot_theta;
bool search_boundary_active = false;
int carried_tag_id = 0;
int preferred_tag_id = 0;
bool carry_guard_active = false;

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
  search_boundary_active = false;
  carry_guard_active = false;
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

// Initialize the robot, optionally open calibration, then run one cleanup.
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
  Serial.println(F("MILESTONE 4. Program starts in 5 s."));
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

  // Start encoder tracking in a local frame. Localization can move that frame
  // to the field coordinates before the first drive leg.
  initOdometry();
  program_running = true;  // From here on, Serial input stops the robot.
  clawHome();
  bool ready = !LOCALIZE_AT_START || localizeFromCorners();
  if (ready && runPlaypen()) {
    Serial.println(F("Cleanup complete. Robot returned to (0, 0)."));
  } else {
    Serial.println(F("Cleanup incomplete. Check the last reported step."));
  }
  Serial.println(F("Send anything to open claw calibration."));

  // Stay stopped when the program ends or gives up.
  stopDriving();
  while (true) { odometryDelay(100); }
}
