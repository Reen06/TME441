// HC-SR04 ultrasonic sensor wired to Arduino Mega pins 22 and 23.
const int ULTRASONIC_TRIG_PIN = 22;
const int ULTRASONIC_ECHO_PIN = 23;
const unsigned long ULTRASONIC_INTERVAL_MS = 60UL;

// Prepare the trigger and echo pins for distance measurements.
void initRangeSensor() {
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
}

// Return the latest measured clearance from the transducer face in cm, or -1
// for an invalid echo. Reuse the previous result between pings.
float ultrasonicRangeCM() {
  static unsigned long last_ping = 0;
  static float previous_range = -1.0f;
  if (last_ping != 0 && millis() - last_ping < ULTRASONIC_INTERVAL_MS) {
    return previous_range;
  }
  last_ping = millis();
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  const unsigned long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 25000UL);
  const float distance = duration * 0.0343f / 2.0f;
  previous_range = (distance >= 2.0f && distance <= 400.0f) ? distance : -1.0f;
  return previous_range;
}

// Project a valid sonar clearance in cm along the robot's forward heading.
PointCM sonarEchoPosition(float clearance_cm) {
  const float distance = SENSOR_AHEAD_OF_AXLE_CM + clearance_cm;
  return {robot_x + distance * cos(robot_theta), robot_y + distance * sin(robot_theta)};
}

// Check whether an echo is in the designated drop-off area beyond the tape.
bool sonarEchoInReturnArea(float clearance_cm) {
  return ORGANIZE_BLOCKS && clearance_cm > 0.0f && insideReturnArea(sonarEchoPosition(clearance_cm));
}
