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

struct BlockView {
  int visible_faces;  // Matching, valid tag detections in one camera frame.
  int preferred_side; // +1 right, -1 left toward the most frontal face.
};

enum SearchResult { SEARCH_CLEAR, SEARCH_FOUND, SEARCH_BLOCKED, SEARCH_FAULT };

// The closest edge, expressed as its outward heading [rad] and distance [cm].
struct DropRoute {
  float heading;
  float distance;
};

// Explicit declarations avoid Arduino's automatic struct-prototype issue.
TagPose measureTag(const HUSKYLENSResult &result);
TagPose rangeAndHeadingToTag(int tag_id, BlockView *block_view = nullptr);
TagPose findPlaypenTag(const int *removed_ids, int removed_count, TagPose *range_recheck = nullptr);
PointCM tagFieldPosition(const TagPose &tag, float beyond_face_cm);
bool initTagCamera();
void printTagDiagnostics();
void logVisibleTag(int id, float range_cm, const __FlashStringHelper *status);
SearchResult scanForBlocks(const int *removed_ids, int removed_count, TagPose &tag,
                           bool map_only, PointCM &last_scan);
SearchResult searchStation(float x, float y, const int *removed_ids, int removed_count,
                           TagPose &tag, PointCM &last_scan);
DropRoute nearestEdge(float x, float y);
bool runPlaypen();
bool driveToBox(int tag_id);
bool readGrabView(int tag_id, BlockView &view, TagPose &pose);
bool approachBox(float stop_cm, float max_travel_cm, bool keep_inside_playpen,
                 float field_y_correction_cm = 0.0f);
void stopDriving();
bool driveDistance(float distance_cm);
bool sidestepRight(float right_cm, float heading_rad);
bool rotateCCW(float angle_degrees);
void initRangeSensor();
float ultrasonicRangeCM();
PointCM sonarEchoPosition(float clearance_cm);
bool sonarEchoInReturnArea(float clearance_cm);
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
bool moveToGrabPosition(int tag_id);
void pickUp();
void drop();
bool flipDroppedBlock(bool keep_inside_playpen = true, float field_y_correction_cm = 0.0f);
bool flipBlock();
bool syncMoveBack(float arm_percent, float arm_seconds, float assy_revs,
                  float assy_seconds, float back_at, float back_cm);
bool flipTest();
void checkStop();
void saveClaw();
bool localizeFromCorners();
bool isCornerTag(int tag_id);
bool insideReturnArea(PointCM point);
void reserveReturnSlots(PointCM centre);
void rememberBlock(int id, float x, float y, float range_cm);
void forgetBlock(int id);
bool deliverToReturnArea(const int *removed_ids, int removed_count);

extern float robot_x;
extern float robot_y;
extern float robot_theta;
bool search_boundary_active = false;
int carried_tag_id = 0;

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

  if (!initTagCamera()) {
    stopDriving();
    while (true) { delay(100); }
  }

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
