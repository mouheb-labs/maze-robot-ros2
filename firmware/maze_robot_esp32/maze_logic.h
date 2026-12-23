// The robot's "brain": it follows the right wall until it leaves the maze.
// The same file is used by the ESP32 and by the ROS 2 simulation.
// Units: metres, seconds, radians.
#pragma once

struct Ranges {
  float front, left, right, back;  // distance seen by each ultrasonic sensor
};

struct Motion {
  float forward;  // m/s, positive = forward
  float turn;     // rad/s, positive = left
};

enum class State {
  FOLLOW_WALL,    // drive along the right wall
  ENTER_OPENING,  // opening on the right: drive to the middle of the junction
  TURN_RIGHT,     // spin 90 degrees on the spot
  LEAVE_CORNER,   // drive into the new corridor
  TURN_LEFT,      // wall in front: spin 90 degrees on the spot
  BACK_UP,        // too close to the wall in front
  FINISHED        // outside the maze
};

inline const char* stateName(State s) {
  switch (s) {
    case State::FOLLOW_WALL:   return "FOLLOW_WALL";
    case State::ENTER_OPENING: return "ENTER_OPENING";
    case State::TURN_RIGHT:    return "TURN_RIGHT";
    case State::LEAVE_CORNER:  return "LEAVE_CORNER";
    case State::TURN_LEFT:     return "TURN_LEFT";
    case State::BACK_UP:       return "BACK_UP";
    default:                   return "FINISHED";
  }
}

class MazeLogic {
 public:
  static constexpr float MAX_RANGE = 1.0f;       // no echo counts as 1 m
  static constexpr float SPEED = 0.15f;          // driving speed
  static constexpr float TURN_SPEED = 1.5f;      // spinning on the spot
  static constexpr float MAX_STEERING = 0.6f;    // corrections while driving
  static constexpr float QUARTER_TURN = 1.571f;  // 90 degrees

  // Corridors are 0.40 m wide. In the middle, every wall is 0.115 m from its sensor.
  static constexpr float WALL_TARGET = 0.115f;
  static constexpr float WALL_LOST = 0.23f;      // farther than this: opening
  static constexpr float WALL_NEAR = 0.15f;      // steer only by a wall closer than this
  static constexpr float MAX_JUMP = 0.02f;       // bigger change in one step: not the same wall
  static constexpr int LOST_COUNT = 2;           // readings in a row to be sure
  static constexpr float FRONT_STOP = 0.12f;     // wall ahead
  static constexpr float TOO_CLOSE = 0.04f;      // almost touching
  static constexpr float ENTER_DISTANCE = 0.10f; // from seeing an opening to its middle
  static constexpr float LEAVE_DISTANCE = 0.25f; // from the middle into the next corridor

  // Outside the maze: nothing in front and on the left for 3 s. The front limit is
  // lower because its 30 degree cone still sees the side wall at about 0.7 m.
  static constexpr float OPEN_LEFT = 0.80f;
  static constexpr float OPEN_FRONT = 0.60f;
  static constexpr float EXIT_TIME = 3.0f;

  static constexpr float KP = 4.0f;              // reaction to the distance error
  static constexpr float KD = 7.0f;              // reaction to how fast it changes

  State state() const { return _state; }

  // Call this at a fixed rate. dt = time since the last call.
  Motion update(const Ranges& r, float dt) {
    if (_state == State::FINISHED) return {0, 0};

    const bool open = r.front > OPEN_FRONT && r.left > OPEN_LEFT;
    _openTime = open ? _openTime + dt : 0;
    if (_openTime >= EXIT_TIME) {
      _state = State::FINISHED;
      return {0, 0};
    }

    _lost = r.right > WALL_LOST ? _lost + 1 : 0;
    chooseState(r);

    switch (_state) {
      case State::TURN_LEFT:
        _left -= TURN_SPEED * dt;
        return {0, TURN_SPEED};
      case State::TURN_RIGHT:
        _left -= TURN_SPEED * dt;
        return {0, -TURN_SPEED};
      case State::BACK_UP:
        return {-SPEED / 2, 0};
      default:
        _left -= SPEED * dt;
        return {SPEED, steering(r, dt)};
    }
  }

 private:
  void go(State s, float amount = 0) {
    _state = s;
    _left = amount;
    _side = NONE;
  }

  void chooseState(const Ranges& r) {
    const bool wallAhead = r.front < FRONT_STOP;
    const bool done = _left <= 0;

    switch (_state) {
      case State::TURN_RIGHT:
        if (done) go(State::LEAVE_CORNER, LEAVE_DISTANCE);
        return;
      case State::TURN_LEFT:
        if (done) go(State::FOLLOW_WALL);
        return;
      case State::BACK_UP:
        if (r.front > 2 * TOO_CLOSE || r.back < TOO_CLOSE) go(State::TURN_LEFT, QUARTER_TURN);
        return;
      case State::ENTER_OPENING:
        // A wall ahead at this distance also means we are in the middle.
        if (done || wallAhead) go(State::TURN_RIGHT, QUARTER_TURN);
        return;
      case State::LEAVE_CORNER:
        if (done) go(State::FOLLOW_WALL);
        break;
      default:
        if (_lost >= LOST_COUNT) {
          go(State::ENTER_OPENING, ENTER_DISTANCE);
          return;
        }
    }
    if (r.front < TOO_CLOSE && r.back > TOO_CLOSE) go(State::BACK_UP);
    else if (wallAhead) go(State::TURN_LEFT, QUARTER_TURN);
  }

  // PD controller: stay at WALL_TARGET from the right wall. Without a right wall,
  // use the left one, or drive straight. In a junction the sensors see wall ends at
  // an angle, so far walls and sudden jumps are ignored.
  float steering(const Ranges& r, float dt) {
    const bool useRight = r.right < WALL_NEAR && _state != State::ENTER_OPENING;
    const Side side = useRight ? RIGHT : r.left < WALL_NEAR ? LEFT : NONE;
    // Positive error = the robot is too far to the left.
    const float error = side == RIGHT ? r.right - WALL_TARGET : WALL_TARGET - r.left;
    const float change = error - _previousError;
    const bool sameWall = side == _side && change < MAX_JUMP && change > -MAX_JUMP;
    _side = side;
    _previousError = error;
    if (side == NONE || !sameWall) {
      _rate = 0;
      return 0;
    }
    // Smooth the rate of change, because ultrasonic readings are noisy.
    _rate += 0.3f * (change / dt - _rate);

    const float turn = -(KP * error + KD * _rate);
    if (turn > MAX_STEERING) return MAX_STEERING;
    if (turn < -MAX_STEERING) return -MAX_STEERING;
    return turn;
  }

  enum Side { NONE, LEFT, RIGHT };

  State _state = State::FOLLOW_WALL;
  float _left = 0;           // what remains of the current turn (rad) or drive (m)
  Side _side = NONE;         // wall used for steering
  float _previousError = 0;
  float _rate = 0;
  float _openTime = 0;
  int _lost = 0;
};
