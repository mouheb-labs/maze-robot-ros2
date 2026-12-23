// Maze robot: ESP32 + L298N + two DC motors + four HC-SR04 sensors.
// The decisions are in maze_logic.h, the same file used by the simulation.

#include "maze_logic.h"

// ---------------------------------------------------------------- pins
// Check these against your wiring.
// The HC-SR04 ECHO pin gives 5 V: use a voltage divider before the ESP32.
struct Sonar { uint8_t trig, echo; };
const Sonar FRONT = {16, 34};
const Sonar LEFT  = {17, 35};
const Sonar RIGHT = {19, 36};
const Sonar BACK  = {23, 39};

struct Wheel { uint8_t enable, in1, in2; };
const Wheel LEFT_WHEEL  = {25, 26, 27};
const Wheel RIGHT_WHEEL = {14, 32, 33};

const uint8_t START_BUTTON = 0;        // BOOT button of the ESP32 board

// --------------------------------------------------------- calibration
const float WHEEL_DISTANCE = 0.176f;   // metres between the wheels (from the CAD)
const float MAX_WHEEL_SPEED = 1.0f;    // m/s at full PWM: measure it on the robot
const int MIN_PWM = 60;                // smallest PWM that moves the robot: measure it

const uint32_t PERIOD_MS = 50;         // 20 decisions per second, like the simulation
const uint32_t ECHO_TIMEOUT_US = 7000; // a little more than 1 m

MazeLogic logic;
bool running = false;

float readSonar(const Sonar& s) {
  digitalWrite(s.trig, LOW);
  delayMicroseconds(3);
  digitalWrite(s.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(s.trig, LOW);
  const uint32_t us = pulseIn(s.echo, HIGH, ECHO_TIMEOUT_US);
  delay(2);  // let the sound fade before the next sensor
  if (us == 0) return MazeLogic::MAX_RANGE;
  // Sound travels 343 m/s, and the pulse is the time to the wall and back.
  return min(us * 343e-6f / 2, MazeLogic::MAX_RANGE);
}

void driveWheel(const Wheel& w, float speed) {
  int pwm = 0;
  if (fabsf(speed) > 0.005f) {
    pwm = MIN_PWM + (int)(fabsf(speed) / MAX_WHEEL_SPEED * (255 - MIN_PWM));
  }
  digitalWrite(w.in1, speed > 0 ? HIGH : LOW);
  digitalWrite(w.in2, speed < 0 ? HIGH : LOW);
  analogWrite(w.enable, constrain(pwm, 0, 255));
}

void drive(const Motion& m) {
  const float side = m.turn * WHEEL_DISTANCE / 2;
  driveWheel(LEFT_WHEEL, m.forward - side);
  driveWheel(RIGHT_WHEEL, m.forward + side);
}

void setup() {
  Serial.begin(115200);
  for (const Wheel& w : {LEFT_WHEEL, RIGHT_WHEEL}) {
    pinMode(w.enable, OUTPUT);
    pinMode(w.in1, OUTPUT);
    pinMode(w.in2, OUTPUT);
  }
  drive({0, 0});
  for (const Sonar& s : {FRONT, LEFT, RIGHT, BACK}) {
    pinMode(s.trig, OUTPUT);
    pinMode(s.echo, INPUT);
  }
  pinMode(START_BUTTON, INPUT_PULLUP);
  Serial.println("Place the robot with a wall on its right, then press BOOT");
}

void loop() {
  static uint32_t last = 0;
  if (!running) {
    if (digitalRead(START_BUTTON) == LOW) {
      delay(1000);  // time to move your hand away
      running = true;
      last = millis();
    }
    return;
  }

  const uint32_t now = millis();
  if (now - last < PERIOD_MS) return;
  const float dt = (now - last) / 1000.0f;
  last = now;

  const Ranges r = {readSonar(FRONT), readSonar(LEFT), readSonar(RIGHT), readSonar(BACK)};
  const State before = logic.state();
  drive(logic.update(r, dt));

  if (logic.state() != before) {
    Serial.printf("%s  F%.2f L%.2f R%.2f B%.2f\n", stateName(logic.state()),
                  r.front, r.left, r.right, r.back);
  }
}
