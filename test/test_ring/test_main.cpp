// Runs the real strategy in a simplified ring: differential drive, first-order motor lag,
// no slipping and no opponent pushing back. It checks the logic, not the physics of a fight.
#include <unity.h>

#include <algorithm>
#include <cmath>
#include <random>

#include "strategy.h"

using namespace sumo;

constexpr double RING = 0.77, EDGE = 0.025;       // radius and white border, m (mini sumo)
constexpr double HALF_TRACK = 0.045;              // half the distance between the wheels, m
constexpr double LAG = 0.05;                      // motor time constant, s
constexpr double SENSOR_X = 0.05, SENSOR_Y = 0.045;
constexpr double DT = 0.001, PI = 3.14159265358979;

static double topSpeed = 0.8;                     // m/s, changes with the battery

struct Robot {
  double x, y, heading, left = 0, right = 0;

  double sensorRadius(double side) const {
    return std::hypot(x + SENSOR_X * std::cos(heading) - side * std::sin(heading),
                      y + SENSOR_X * std::sin(heading) + side * std::cos(heading));
  }
  void step(Motors m) {
    left += (m.left / 255.0 * topSpeed - left) * DT / LAG;
    right += (m.right / 255.0 * topSpeed - right) * DT / LAG;
    const double v = (left + right) / 2;
    heading += (right - left) / (2 * HALF_TRACK) * DT;
    x += v * std::cos(heading) * DT;
    y += v * std::sin(heading) * DT;
  }
};

static Robot randomStart(std::mt19937& rng) {
  std::uniform_real_distribution<double> unit(0, 1);
  const double r = 0.6 * RING * std::sqrt(unit(rng)), a = 2 * PI * unit(rng);
  return {r * std::cos(a), r * std::sin(a), 2 * PI * unit(rng)};
}

static Inputs readLine(const Robot& robot) {
  Inputs in;
  in.start = true;
  in.lineLeft = robot.sensorRadius(SENSOR_Y) > RING - EDGE;
  in.lineRight = robot.sensorRadius(-SENSOR_Y) > RING - EDGE;
  return in;
}

void setUp() {}
void tearDown() {}

static void stayInside(double speed) {
  topSpeed = speed;
  std::mt19937 rng(1);
  for (int round = 0; round < 200; ++round) {
    Robot robot = randomStart(rng);
    Strategy s;
    s.update(Inputs(), 0);
    double farthest = 0;
    for (uint32_t t = 0; t < 65000; ++t) {
      robot.step(s.update(readLine(robot), t));
      farthest = std::max(farthest, std::hypot(robot.x, robot.y));
    }
    TEST_ASSERT_TRUE_MESSAGE(farthest < RING, "robot centre crossed the edge");
  }
}

static void reachOpponent(double speed) {
  topSpeed = speed;
  std::mt19937 rng(2);
  int reached = 0;
  for (int round = 0; round < 200; ++round) {
    Robot robot = randomStart(rng);
    const Robot enemy = randomStart(rng);
    Strategy s;
    s.update(Inputs(), 0);
    for (uint32_t t = 0; t < 35000; ++t) {
      Inputs in = readLine(robot);
      const double dx = enemy.x - robot.x, dy = enemy.y - robot.y;
      const double distance = std::hypot(dx, dy);
      const double bearing = std::remainder(std::atan2(dy, dx) - robot.heading, 2 * PI);
      if (distance < 0.5) {  // sensor range
        in.enemyCenter = std::fabs(bearing) < 0.17;
        in.enemyLeft = bearing > 0.12 && bearing < 0.6;
        in.enemyRight = bearing < -0.12 && bearing > -0.6;
      }
      robot.step(s.update(in, t));
      if (t >= 5000 && distance < 0.1) {
        ++reached;
        break;
      }
    }
  }
  TEST_ASSERT_GREATER_OR_EQUAL_INT(190, reached);
}

void test_stays_in_the_ring_low_battery() { stayInside(0.65); }
void test_stays_in_the_ring_nominal() { stayInside(0.8); }
void test_stays_in_the_ring_full_battery() { stayInside(0.95); }
void test_reaches_opponent_low_battery() { reachOpponent(0.65); }
void test_reaches_opponent_nominal() { reachOpponent(0.8); }
void test_reaches_opponent_full_battery() { reachOpponent(0.95); }

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_stays_in_the_ring_low_battery);
  RUN_TEST(test_stays_in_the_ring_nominal);
  RUN_TEST(test_stays_in_the_ring_full_battery);
  RUN_TEST(test_reaches_opponent_low_battery);
  RUN_TEST(test_reaches_opponent_nominal);
  RUN_TEST(test_reaches_opponent_full_battery);
  return UNITY_END();
}
