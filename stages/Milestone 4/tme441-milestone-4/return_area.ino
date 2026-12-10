/* Plan and drive obstacle-aware routes to four slots in the return area. */

const int CARRY_GRID_SIDE = 11;
const int CARRY_GRID_COUNT = CARRY_GRID_SIDE * CARRY_GRID_SIDE;
const int MAX_SONAR_OBSTACLES = 6;
const float MAPPED_BLOCK_RADIUS_CM = 9.0f;  // Cube footprint plus position error.
const float CARRY_LANE_Y_CM = 33.0f;
const float CARRY_LEG_CM = 10.0f;
const float CARRY_SPEED_CM_S = 8.0f;
const float CARRY_POSITION_TOL_CM = 0.8f;
const float CARRY_HEADING_TOL_DEG = 1.0f;
const float CARRY_STOP_ECHO_CM = 27.0f;
const float FLIPPED_BLOCK_REACH_CM = CARRY_BLOCK_FORWARD_CM + FLIPS_PER_DROP * FLIP_CUBE_FORWARD_CM;
const int MAX_CARRY_LEGS = 55;
const unsigned long CARRY_SETTLE_MS = 150UL;

struct MappedBlock {
  int id;
  PointCM centre;
  float range_cm;
};

enum CarryResult { CARRY_ARRIVED, CARRY_BLOCKED, CARRY_FAULT };

CarryResult moveToReturnLane(PointCM lane, const int *removed_ids, int removed_count);

MappedBlock mapped_blocks[MAX_BLOCKS] = {};
PointCM sonar_obstacles[MAX_SONAR_OBSTACLES];
int sonar_obstacle_count = 0;
int next_sonar_obstacle = 0;
bool used_return_slots[MAX_BLOCKS] = {};
bool carry_sonar_blocked = false;

// Store the estimated centre (x, y) in cm for a block's learned ID. Keep the
// closest view because the apparent tag size is a better range cue up close.
void rememberBlock(int id, float x, float y, float range_cm) {
  for (MappedBlock &block : mapped_blocks) {
    if (block.id == id) {
      if (range_cm < block.range_cm) block = {id, {x, y}, range_cm};
      return;
    }
  }
  for (MappedBlock &block : mapped_blocks) {
    if (block.id == 0) {
      block = {id, {x, y}, range_cm};
      Serial.print(F("Mapped cube ID: ")); Serial.println(id);
      return;
    }
  }
}

// Clear the obstacle estimate for a block once its learned ID is in the claw.
void forgetBlock(int id) {
  for (MappedBlock &block : mapped_blocks) {
    if (block.id == id) block.id = 0;
  }
}

// Return the distance in cm between field points a and b.
float pointDistance(PointCM a, PointCM b) {
  return hypot(a.x - b.x, a.y - b.y);
}

// Test a point in field coordinates against the drop-off area outside the tape.
bool insideReturnArea(PointCM point) {
  return point.x >= RETURN_X_MIN_CM && point.x <= RETURN_X_MAX_CM &&
      point.y >= RETURN_Y_MIN_CM && point.y < 0.0f;
}

// Reserve every drop slot whose cube could overlap a cube observed at centre.
void reserveReturnSlots(PointCM centre) {
  const float spacing = 2.0f * sqrt(2.0f) * BLOCK_HALF_WIDTH_CM;
  for (int slot = 0; slot < MAX_BLOCKS; ++slot) {
    if (pointDistance(centre, RETURN_SLOTS[slot]) <= spacing) used_return_slots[slot] = true;
  }
}

// Check the forward sonar during a carry. Add an in-field echo beyond the
// held cube to the map and request a stop if the echo is within braking range.
bool carryingObstacleDetected() {
  const float clearance = ultrasonicRangeCM();
  if (clearance <= CARRY_SELF_ECHO_CM || clearance > CARRY_STOP_ECHO_CM) return false;

  const PointCM echo = sonarEchoPosition(clearance);
  if (!insidePlaypen(echo.x, echo.y, 0.0f)) return false;
  bool mapped = false;
  for (int i = 0; i < sonar_obstacle_count; ++i) {
    if (pointDistance(echo, sonar_obstacles[i]) <= MAPPED_BLOCK_RADIUS_CM) mapped = true;
  }
  if (!mapped) {
    sonar_obstacles[next_sonar_obstacle] = echo;
    next_sonar_obstacle = (next_sonar_obstacle + 1) % MAX_SONAR_OBSTACLES;
    if (sonar_obstacle_count < MAX_SONAR_OBSTACLES) ++sonar_obstacle_count;
  }
  carry_sonar_blocked = true;
  Serial.print(F("Carry path blocked by sonar [cm]: ")); Serial.println(clearance);
  return true;
}

// Return true if a cube centred at obstacle intersects the swept loaded
// footprint while the axle turns or travels along the segment a to b.
bool blocksSegment(PointCM a, PointCM b, PointCM obstacle) {
  const float dx = b.x - a.x;
  const float dy = b.y - a.y;
  const float squared_length = dx * dx + dy * dy;
  float t = 0.0f;
  if (squared_length > 0.0f) {
    const float projection = ((obstacle.x - a.x) * dx + (obstacle.y - a.y) * dy) / squared_length;
    t = constrain(projection, 0.0f, 1.0f);
  }
  const float clearance = CARRY_SWEEP_RADIUS_CM + MAPPED_BLOCK_RADIUS_CM;
  const float error_x = obstacle.x - (a.x + t * dx);
  const float error_y = obstacle.y - (a.y + t * dy);
  return error_x * error_x + error_y * error_y < clearance * clearance;
}

// Return whether the loaded robot can turn and travel between points a and b.
bool carrySegmentClear(PointCM a, PointCM b) {
  for (const MappedBlock &block : mapped_blocks) {
    if (block.id != 0 && blocksSegment(a, b, block.centre)) return false;
  }
  for (int i = 0; i < sonar_obstacle_count; ++i) {
    if (blocksSegment(a, b, sonar_obstacles[i])) return false;
  }
  return true;
}

// Return the interior field coordinates of a row-major carrying grid node.
PointCM carryGridPoint(int node) {
  const float spacing = (PLAYPEN_SIZE_CM - 2.0f * SEARCH_WAYPOINT_INSET_CM) / (CARRY_GRID_SIDE - 1);
  return {SEARCH_WAYPOINT_INSET_CM + (node % CARRY_GRID_SIDE) * spacing,
          SEARCH_WAYPOINT_INSET_CM + (node / CARRY_GRID_SIDE) * spacing};
}

// Use a clear direct line when available. Otherwise search the carrying grid
// for a route from start to goal. Return its first waypoint in next.
bool planCarryWaypoint(PointCM start, PointCM goal, PointCM &next) {
  if (carrySegmentClear(start, goal)) {
    next = goal;
    return true;
  }
  if (!carrySegmentClear(start, start) || !carrySegmentClear(goal, goal)) return false;

  float cost[CARRY_GRID_COUNT];
  int parent[CARRY_GRID_COUNT];
  bool closed[CARRY_GRID_COUNT] = {};
  for (int i = 0; i < CARRY_GRID_COUNT; ++i) {
    const PointCM point = carryGridPoint(i);
    cost[i] = carrySegmentClear(start, point) ? pointDistance(start, point) : INFINITY;
    parent[i] = -1;
  }

  for (int step = 0; step < CARRY_GRID_COUNT; ++step) {
    checkStop();
    int current = -1;
    float best = INFINITY;
    for (int i = 0; i < CARRY_GRID_COUNT; ++i) {
      if (closed[i] || !isfinite(cost[i])) continue;
      const float estimate = cost[i] + pointDistance(carryGridPoint(i), goal);
      if (estimate < best) {
        current = i;
        best = estimate;
      }
    }
    if (current < 0) return false;
    const PointCM point = carryGridPoint(current);
    if (carrySegmentClear(point, goal)) {
      while (parent[current] >= 0) current = parent[current];
      next = carryGridPoint(current);
      return true;
    }
    closed[current] = true;

    const int row = current / CARRY_GRID_SIDE;
    const int col = current % CARRY_GRID_SIDE;
    for (int y = max(0, row - 1); y <= min(CARRY_GRID_SIDE - 1, row + 1); ++y) {
      for (int x = max(0, col - 1); x <= min(CARRY_GRID_SIDE - 1, col + 1); ++x) {
        const int neighbor = y * CARRY_GRID_SIDE + x;
        if (closed[neighbor]) continue;
        const PointCM destination = carryGridPoint(neighbor);
        const float new_cost = cost[current] + pointDistance(point, destination);
        if (new_cost < cost[neighbor] && carrySegmentClear(point, destination)) {
          cost[neighbor] = new_cost;
          parent[neighbor] = current;
        }
      }
    }
  }
  return false;
}

// Drive distance_cm straight ahead while watching the forward sonar.
// Return false on an obstacle stop or any other movement fault.
bool advanceWithBlock(float distance_cm) {
  carry_sonar_blocked = false;
  carry_guard_active = true;
  const bool ok = moveWheels(distance_cm, distance_cm, CARRY_SPEED_CM_S);
  carry_guard_active = false;
  return ok;
}

// Plan short carrying legs to lane, refreshing the map of remaining blocks
// en route. Report arrival, an obstructed route, or a camera/motion fault.
CarryResult moveToReturnLane(PointCM lane, const int *removed_ids, int removed_count) {
  for (int step = 0; step < MAX_CARRY_LEGS; ++step) {
    updateOdometry();
    const PointCM start = {robot_x, robot_y};
    if (pointDistance(start, lane) <= CARRY_POSITION_TOL_CM) return CARRY_ARRIVED;
    PointCM next;
    if (!planCarryWaypoint(start, lane, next)) return CARRY_BLOCKED;

    const float heading = atan2(next.y - start.y, next.x - start.x);
    if (!faceHeadingWithin(heading, CARRY_HEADING_TOL_DEG)) return CARRY_FAULT;
    odometryDelay(CARRY_SETTLE_MS);
    if (findPlaypenTag(removed_ids, removed_count).status < 0) return CARRY_FAULT;

    const PointCM current = {robot_x, robot_y};
    const float distance = min(CARRY_LEG_CM, pointDistance(current, next));
    const PointCM end = {current.x + distance * cos(robot_theta), current.y + distance * sin(robot_theta)};
    if (!carrySegmentClear(current, end)) continue;
    if (!advanceWithBlock(distance)) {
      if (!carry_sonar_blocked) return CARRY_FAULT;
      const float moved = pointDistance({robot_x, robot_y}, current);
      if (moved > 0.5f && !driveDistance(-moved)) return CARRY_FAULT;
    }
  }
  return CARRY_BLOCKED;
}

// Return whether a remaining obstacle intersects a straight southbound
// delivery lane from the current axle pose to the slot's release axle pose.
bool blocksReturnLane(PointCM release, PointCM obstacle) {
  const float width = max(0.5f * TRACK_WIDTH_CM + BLOCK_HALF_WIDTH_CM,
                          GRAB_SHIFT_RIGHT_CM + 1.42f * BLOCK_HALF_WIDTH_CM);
  const float clearance = width + MAPPED_BLOCK_RADIUS_CM;
  return fabs(obstacle.x - release.x) < clearance &&
      obstacle.y > release.y - CARRY_BLOCK_FORWARD_CM - 2.0f * MAPPED_BLOCK_RADIUS_CM &&
      obstacle.y < CARRY_LANE_Y_CM + SEARCH_FOOTPRINT_CM + MAPPED_BLOCK_RADIUS_CM;
}

// Return whether all remaining mapped cubes and sonar obstacles clear release's lane.
bool returnLaneClear(PointCM release) {
  for (const MappedBlock &block : mapped_blocks) {
    if (block.id != 0 && blocksReturnLane(release, block.centre)) return false;
  }
  for (int i = 0; i < sonar_obstacle_count; ++i) {
    if (blocksReturnLane(release, sonar_obstacles[i])) return false;
  }
  return true;
}

// With the robot at the release pose, check that the predicted flipped cube
// stays fully within the return area even if it lands on a diagonal.
bool blockFitsReturnArea() {
  const float x = robot_x + FLIPPED_BLOCK_REACH_CM * cos(robot_theta) - GRAB_SHIFT_RIGHT_CM * sin(robot_theta);
  const float y = robot_y + FLIPPED_BLOCK_REACH_CM * sin(robot_theta) + GRAB_SHIFT_RIGHT_CM * cos(robot_theta);
  const float radius = sqrt(2.0f) * BLOCK_HALF_WIDTH_CM;
  return x - radius >= RETURN_X_MIN_CM && x + radius <= RETURN_X_MAX_CM &&
      y - radius >= RETURN_Y_MIN_CM && y + radius <= 0.0f;
}

// Deliver the held block into an unused slot and flip it there. Consult the
// removed ID list during camera checks. Returns false if no slot is reachable.
bool deliverToReturnArea(const int *removed_ids, int removed_count) {
  // Reverse the straight pickup leg before the first loaded turn.
  Serial.println(F("Carry: backing out from pickup."));
  if (!driveDistance(-(GRAB_BACK_CM + GRAB_FORWARD_CM))) {
    Serial.println(F("ERROR: Could not reverse after pickup."));
    return false;
  }
  for (int slot = 0; slot < MAX_BLOCKS; ++slot) {
    if (used_return_slots[slot]) continue;
    Serial.print(F("Carry: trying drop slot ")); Serial.println(slot + 1);

    const PointCM target = RETURN_SLOTS[slot];
    // When facing south, the left-mounted claw is on the field's +X side.
    const PointCM release = {target.x - GRAB_SHIFT_RIGHT_CM, target.y + FLIPPED_BLOCK_REACH_CM};
    const PointCM lane = {release.x, CARRY_LANE_Y_CM};
    if (!returnLaneClear(release)) {
      Serial.println(F("Carry: drop lane blocked by a mapped obstacle."));
      continue;
    }
    const CarryResult result = moveToReturnLane(lane, removed_ids, removed_count);
    if (result == CARRY_FAULT) {
      Serial.println(F("ERROR: Camera or movement failed on the carry route."));
      return false;
    }
    if (result == CARRY_BLOCKED) {
      Serial.println(F("Carry: no clear path to this drop lane."));
      continue;
    }

    Serial.println(F("Carry: at drop lane, turning toward the slot."));
    if (!faceHeadingWithin(-PI / 2.0f, CARRY_HEADING_TOL_DEG)) {
      Serial.println(F("ERROR: Could not align with the drop slot."));
      return false;
    }
    odometryDelay(CARRY_SETTLE_MS);
    if (findPlaypenTag(removed_ids, removed_count).status < 0) return false;
    if (used_return_slots[slot]) {
      Serial.println(F("Carry: drop slot already occupied."));
      continue;
    }
    if (!returnLaneClear(release)) {
      Serial.println(F("Carry: obstacle detected in the drop lane."));
      continue;
    }

    const float lane_y = robot_y;
    const float travel = (lane_y - release.y) / -sin(robot_theta);
    if (travel <= 0.0f || release.y <= 0.0f) return false;
    if (!advanceWithBlock(travel)) {
      const float backing = (lane_y - robot_y) / -sin(robot_theta);
      if (!carry_sonar_blocked || !driveDistance(-backing)) return false;
      continue;
    }
    if (!blockFitsReturnArea()) {
      Serial.println(F("Predicted block placement crosses the return-area tape."));
      if (!driveDistance(-travel)) return false;
      continue;
    }
    Serial.print(F("Return area slot: ")); Serial.println(slot + 1);
    drop();
    if (!flipDroppedBlock()) return false;
    used_return_slots[slot] = true;
    return true;
  }
  Serial.println(F("ERROR: No open route to an unused return-area slot."));
  return false;
}
