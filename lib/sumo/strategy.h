#pragma once
#include <stdint.h>

// Decision logic of the robot. No Arduino dependency, so it runs in tests on a PC.
namespace sumo {

struct Inputs {
  bool start = false;  // level from the start module: high = fight, low = stop
  bool lineLeft = false;
  bool lineRight = false;
  bool enemyLeft = false;
  bool enemyCenter = false;
  bool enemyRight = false;
};

struct Motors {
  int16_t left = 0;  // -255 (full reverse) to 255 (full forward)
  int16_t right = 0;

  // C++11 (Arduino Uno) needs these because of the default member values.
  Motors() = default;
  Motors(int16_t l, int16_t r) : left(l), right(r) {}
};

enum class State : uint8_t { Stopped, Countdown, Search, Attack, Reverse, Turn };

struct Config {
  uint32_t countdownMs = 5000;
  uint32_t reverseMs = 180;
  uint32_t turnMs = 130;
  uint32_t spinMs = 450;       // search: spin at least this long...
  uint32_t spinRangeMs = 420;  // ...plus a pseudo-random time below this...
  uint32_t advanceMs = 800;    // ...then move ahead to change position
  int16_t attackSpeed = 255;
  int16_t steerSpeed = 110;  // inner wheel while curving into the opponent
  int16_t searchSpeed = 150;
  int16_t escapeSpeed = 220;
};

class Strategy {
 public:
  explicit Strategy(const Config& config = Config()) : config_(config) {}
  Motors update(const Inputs& in, uint32_t nowMs);
  State state() const { return state_; }

 private:
  void enter(State next, uint32_t nowMs);
  Motors search(uint32_t nowMs);
  Motors attack(const Inputs& in);

  Config config_;
  State state_ = State::Stopped;
  uint32_t since_ = 0;
  int8_t turnDirection_ = 1;  // 1 = clockwise (right), -1 = counterclockwise
  uint16_t random_ = 0xACE1;
  uint32_t spin_ = 0;
  bool released_ = false;     // start must be seen low once after power-up
};

}  // namespace sumo
