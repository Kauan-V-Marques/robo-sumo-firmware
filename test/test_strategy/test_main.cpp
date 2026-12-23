#include <unity.h>

#include "strategy.h"

using namespace sumo;

void setUp() {}
void tearDown() {}

static Inputs go() {
  Inputs in;
  in.start = true;
  return in;
}

// Returns a robot that has just finished the countdown, at t0 + 5000 ms.
static Strategy fighting(uint32_t t0 = 0, const Config& config = Config()) {
  Strategy s(config);
  s.update(Inputs(), t0);
  s.update(go(), t0);
  s.update(go(), t0 + 5000);
  return s;
}

static void expect(int left, int right, Motors m) {
  TEST_ASSERT_EQUAL_INT(left, m.left);
  TEST_ASSERT_EQUAL_INT(right, m.right);
}

void test_stays_still_during_countdown_even_with_enemy_and_line() {
  Strategy s;
  s.update(Inputs(), 0);
  Inputs in = go();
  in.enemyCenter = in.lineLeft = true;
  for (uint32_t t = 0; t < 5000; t += 10) expect(0, 0, s.update(in, t));
  TEST_ASSERT_TRUE(s.state() == State::Countdown);
}

void test_does_not_start_if_powered_up_with_start_high() {
  Strategy s;
  expect(0, 0, s.update(go(), 0));
  expect(0, 0, s.update(go(), 60000));
  TEST_ASSERT_TRUE(s.state() == State::Stopped);
}

void test_stop_signal_cuts_the_motors_and_restarts_the_countdown() {
  Strategy s = fighting();
  Inputs in = go();
  in.enemyCenter = true;
  expect(255, 255, s.update(in, 5010));
  expect(0, 0, s.update(Inputs(), 5020));
  expect(0, 0, s.update(in, 5030));
  expect(0, 0, s.update(in, 10029));
  expect(255, 255, s.update(in, 10030));
}

void test_attack_steers_towards_the_enemy() {
  Strategy s = fighting();
  Inputs in = go();
  in.enemyRight = true;
  expect(255, -110, s.update(in, 5010));
  in.enemyCenter = true;
  expect(255, 110, s.update(in, 5020));
  in.enemyRight = false;
  in.enemyLeft = true;
  expect(110, 255, s.update(in, 5030));
}

void test_edge_interrupts_an_attack() {
  Strategy s = fighting();
  Inputs in = go();
  in.enemyCenter = true;
  s.update(in, 5010);
  in.lineLeft = true;
  expect(-220, -220, s.update(in, 5020));
  in.lineLeft = false;
  expect(-220, -220, s.update(in, 5199));  // the enemy does not cut the escape short
  expect(220, -220, s.update(in, 5200));   // line on the left: turn right
  expect(255, 255, s.update(in, 5330));
}

void test_right_edge_turns_left() {
  Strategy s = fighting();
  Inputs in = go();
  in.lineRight = true;
  s.update(in, 5010);
  expect(-220, 220, s.update(go(), 5190));
  expect(150, 150, s.update(go(), 5320));  // then crosses the ring instead of spinning
}

void test_search_goes_to_the_side_where_the_enemy_was_lost() {
  Config config;
  config.spinRangeMs = 0;  // fixed spin, so the timing is exact
  Strategy s = fighting(0, config);
  Inputs in = go();
  in.enemyLeft = true;
  s.update(in, 5010);
  expect(-150, 150, s.update(go(), 5020));
  expect(-150, 150, s.update(go(), 5469));
  expect(150, 150, s.update(go(), 5470));   // after spinning, advances...
  expect(-150, 150, s.update(go(), 6270));  // ...and spins again
}

void test_timers_survive_millis_overflow() {
  const uint32_t t0 = UINT32_MAX - 1000;
  Strategy s;
  s.update(Inputs(), t0);
  s.update(go(), t0);
  expect(0, 0, s.update(go(), t0 + 4999));
  expect(150, -150, s.update(go(), t0 + 5000));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_stays_still_during_countdown_even_with_enemy_and_line);
  RUN_TEST(test_does_not_start_if_powered_up_with_start_high);
  RUN_TEST(test_stop_signal_cuts_the_motors_and_restarts_the_countdown);
  RUN_TEST(test_attack_steers_towards_the_enemy);
  RUN_TEST(test_edge_interrupts_an_attack);
  RUN_TEST(test_right_edge_turns_left);
  RUN_TEST(test_search_goes_to_the_side_where_the_enemy_was_lost);
  RUN_TEST(test_timers_survive_millis_overflow);
  return UNITY_END();
}
