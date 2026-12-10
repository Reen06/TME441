#pragma once

// Use corner tags for a random start and deliver cubes to the return area.
const bool ORGANIZE_BLOCKS = true;
const bool LOCALIZE_AT_START = true;

// Floor coordinates are in cm. Home is (0, 0) facing +X in every mode.
const float PLAYPEN_SIZE_CM = 150.0f;
const int MIN_BLOCKS = 2;
const int MAX_BLOCKS = 4;

// Measure the farthest point of the robot with the claw homed and tune these
// clearances on the floor. The waypoint inset also allows for pose error.
const float SEARCH_FOOTPRINT_CM = 20.0f;
const float SEARCH_WAYPOINT_INSET_CM = 25.0f;
const float PICKUP_AXLE_INSET_CM = 2.0f;

const float SENSOR_AHEAD_OF_AXLE_CM = 11.0f;  // Horizontal distance to the ultrasonic sensor face.
const float BLOCK_HALF_WIDTH_CM = 4.0f;
const float TAG_EDGE_TOLERANCE_CM = 8.0f;
const float TAG_SEARCH_RANGE_CM = 150.0f;  // Maximum estimated range accepted for a cube tag.

struct PointCM {
  float x;
  float y;
};

// Corner coordinates are the centres of the printed tags projected to the floor.
// IDs are the ones displayed by the HuskyLens after learning.
const int CORNER_TAG_COUNT = 3;
const int CORNER_TAG_IDS[CORNER_TAG_COUNT] = {1, 2, 3};
const PointCM CORNER_TAGS[CORNER_TAG_COUNT] = {
  {0.0f, PLAYPEN_SIZE_CM},                 // Tag 1, top left.
  {PLAYPEN_SIZE_CM, PLAYPEN_SIZE_CM},      // Tag 2, top right.
  {PLAYPEN_SIZE_CM, 0.0f}                 // Tag 3, bottom right.
};
const float CAMERA_FORWARD_OF_AXLE_CM = 11.0f;
const float CAMERA_LEFT_OF_AXLE_CM = 0.0f;
const float CAMERA_YAW_DEG = 0.0f;  // Positive when the camera points left.

// Four slot centres in the 60 by 30 cm area between home and Tag 3.
const float RETURN_X_MIN_CM = 45.0f;
const float RETURN_X_MAX_CM = 105.0f;
const float RETURN_Y_MIN_CM = -30.0f;
const PointCM RETURN_SLOTS[MAX_BLOCKS] = {
  {54.0f, -15.0f}, {68.0f, -15.0f}, {82.0f, -15.0f}, {96.0f, -15.0f}
};
const float CARRY_BLOCK_FORWARD_CM = 20.0f;  // Axle to the lowered cube's centre.
const float RETURN_FLIP_FORWARD_CM = 2.0f;  // Estimated outward motion during the flip.
const float CARRY_SWEEP_RADIUS_CM = 27.0f;  // Farthest point from axle with cube held.
const float CARRY_SELF_ECHO_CM = 13.0f;  // Maximum sonar echo from the held cube.
