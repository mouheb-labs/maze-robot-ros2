// Fast 2D check of maze_logic.h, without ROS or Gazebo.
// Usage: test_maze_logic maze1.txt maze2.txt ...
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <string>
#include <vector>
#include "../firmware/maze_robot_esp32/maze_logic.h"

// Imperfections of a real robot. Change them with -D to see what the logic accepts.
#ifndef TURN_ERROR
#define TURN_ERROR 1.0    // 1.05 = the robot turns 5 % too much
#endif
#ifndef MOTOR_LAG
#define MOTOR_LAG 0.1     // seconds
#endif
#ifndef SENSOR_DELAY
#define SENSOR_DELAY 1    // decisions made with old readings (1 = 0.05 s old)
#endif

const double CELL = 0.40, WALL = 0.012;
const double HALF_BODY = 0.075, HALF_WIDTH = 0.104, WHEEL_R = 0.034;

struct Box { double x0, y0, x1, y1; };

std::vector<Box> walls;
double startX, startY, startYaw, mazeSize;

bool load(const char* path) {
  std::ifstream in(path);
  std::vector<std::string> g;
  for (std::string line; std::getline(in, line);)
    if (!line.empty()) g.push_back(line);
  if (g.empty()) return false;
  walls.clear();
  const int n = g.size();
  mazeSize = (n - 1) * CELL / 2;
  auto pos = [](int i) { return i * CELL / 2; };
  for (int r = 0; r < n; r++)
    for (int c = 0; c < n; c++) {
      const double x = pos(c), y = pos(n - 1 - r);
      if (g[r][c] == 'S') {
        startX = x;
        startY = y;
        startYaw = g[r][c + 1] != '#' ? 0 : M_PI / 2;  // always a wall on the right
      }
      if (g[r][c] != '#') continue;
      if (r % 2 == 0 && c % 2 == 1) walls.push_back({x - CELL / 2, y - WALL / 2, x + CELL / 2, y + WALL / 2});
      if (r % 2 == 1 && c % 2 == 0) walls.push_back({x - WALL / 2, y - CELL / 2, x + WALL / 2, y + CELL / 2});
    }
  return true;
}

double ray(double x, double y, double a) {
  double best = MazeLogic::MAX_RANGE;
  const double dx = std::cos(a), dy = std::sin(a);
  for (const Box& b : walls) {
    double t0 = 0, t1 = best;
    const double o[2] = {x, y}, d[2] = {dx, dy}, lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
    bool hit = true;
    for (int k = 0; k < 2 && hit; k++) {
      if (std::fabs(d[k]) < 1e-9) { hit = o[k] > lo[k] && o[k] < hi[k]; continue; }
      double a0 = (lo[k] - o[k]) / d[k], a1 = (hi[k] - o[k]) / d[k];
      if (a0 > a1) std::swap(a0, a1);
      t0 = std::max(t0, a0);
      t1 = std::min(t1, a1);
      hit = t0 <= t1;
    }
    if (hit) best = std::min(best, t0);
  }
  return best;
}

// An ultrasonic sensor sees the nearest object inside a cone of +-15 degrees.
float sonar(double x, double y, double yaw, double dir, std::mt19937& rng) {
  const double a = yaw + dir;
  double best = MazeLogic::MAX_RANGE;
  for (int i = -4; i <= 4; i++)
    best = std::min(best, ray(x + HALF_BODY * std::cos(a), y + HALF_BODY * std::sin(a), a + i * 0.0654));
  if (best < MazeLogic::MAX_RANGE) best += std::normal_distribution<double>(0, 0.003)(rng);
  return std::max(best, 0.02);
}

// Is the point (robot frame) inside the body or a wheel?
bool insideRobot(double x, double y) {
  if (std::fabs(x) < HALF_BODY && std::fabs(y) < HALF_BODY) return true;
  return std::fabs(x) < WHEEL_R && std::fabs(y) < HALF_WIDTH;
}

// Walls are thin, so test points all along each wall, every 6 mm.
bool touches(double x, double y, double yaw) {
  const double c = std::cos(yaw), s = std::sin(yaw), step = WALL / 2;
  for (const Box& b : walls) {
    if (b.x0 > x + 0.12 || b.x1 < x - 0.12 || b.y0 > y + 0.12 || b.y1 < y - 0.12) continue;
    for (double px = b.x0; px <= b.x1 + 1e-6; px += step)
      for (double py = b.y0; py <= b.y1 + 1e-6; py += step) {
        const double dx = px - x, dy = py - y;
        if (insideRobot(dx * c + dy * s, -dx * s + dy * c)) return true;
      }
  }
  return false;
}

int main(int argc, char** argv) {
  int failures = 0;
  for (int i = 1; i < argc; i++) {
    if (!load(argv[i])) { std::printf("cannot read %s\n", argv[i]); return 2; }
    std::mt19937 rng(42);
    MazeLogic logic;
    double x = startX, y = startY, yaw = startYaw, t = 0, v = 0, w = 0;
    int hits = 0;
    bool wasTouching = false;
    const double dt = 0.05;
    std::vector<Ranges> readings;
    while (t < 400 && logic.state() != State::FINISHED) {
      const Ranges r = {sonar(x, y, yaw, 0, rng), sonar(x, y, yaw, M_PI / 2, rng),
                        sonar(x, y, yaw, -M_PI / 2, rng), sonar(x, y, yaw, M_PI, rng)};
      readings.push_back(r);
      const Motion m = logic.update(readings[std::max<int>(0, readings.size() - 1 - SENSOR_DELAY)], dt);
      for (int k = 0; k < 10; k++) {
        v += (m.forward - v) * dt / 10 / MOTOR_LAG;
        w += (m.turn * TURN_ERROR - w) * dt / 10 / MOTOR_LAG;
        x += v * std::cos(yaw) * dt / 10;
        y += v * std::sin(yaw) * dt / 10;
        yaw += w * dt / 10;
      }
      const bool now = touches(x, y, yaw);
      if (now && !wasTouching) {
        hits++;
        if (hits == 1) std::printf("  first contact: t=%.1f x=%.2f y=%.2f yaw=%.0f state=%s\n", t, x, y, yaw * 57.3, stateName(logic.state()));
      }
      wasTouching = now;
      t += dt;
    }
    const bool outside = x < 0 || y < 0 || x > mazeSize || y > mazeSize;
    const bool found = logic.state() == State::FINISHED && outside;
    const bool ok = found && hits == 0;
    std::printf("%s %s: %s in %.0f s, %d wall contact(s)\n", ok ? "PASS" : "FAIL", argv[i],
                found ? "exit found" : "exit NOT found", t, hits);
    failures += !ok;
  }
  return failures ? 1 : 0;
}
