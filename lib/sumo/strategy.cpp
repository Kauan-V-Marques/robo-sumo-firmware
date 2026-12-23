#include "strategy.h"

namespace sumo {

void Strategy::enter(State next, uint32_t nowMs) {
  state_ = next;
  since_ = nowMs;
  if (next != State::Search) return;
  // 16-bit xorshift: cheap on an AVR and repeatable in tests.
  random_ ^= static_cast<uint16_t>(random_ << 7);
  random_ ^= static_cast<uint16_t>(random_ >> 9);
  random_ ^= static_cast<uint16_t>(random_ << 8);
  spin_ = config_.spinMs + (config_.spinRangeMs ? random_ % config_.spinRangeMs : 0);
}

Motors Strategy::update(const Inputs& in, uint32_t nowMs) {
  if (!in.start) {
    released_ = true;
    enter(State::Stopped, nowMs);
    return {};
  }
  if (!released_) return {};
  if (state_ == State::Stopped) enter(State::Countdown, nowMs);

  // Unsigned subtraction stays correct when millis() wraps around.
  if (state_ == State::Countdown) {
    if (nowMs - since_ < config_.countdownMs) return {};
    enter(State::Search, nowMs);
  }

  // The edge outranks everything, including an attack in progress.
  if ((in.lineLeft || in.lineRight) && state_ != State::Reverse) {
    turnDirection_ = in.lineLeft ? 1 : -1;  // turn away from the side that saw the line
    enter(State::Reverse, nowMs);
  }
  if (state_ == State::Reverse) {
    if (nowMs - since_ < config_.reverseMs) {
      return {static_cast<int16_t>(-config_.escapeSpeed),
              static_cast<int16_t>(-config_.escapeSpeed)};
    }
    enter(State::Turn, nowMs);
  }
  if (state_ == State::Turn) {
    if (nowMs - since_ < config_.turnMs) {
      return {static_cast<int16_t>(turnDirection_ * config_.escapeSpeed),
              static_cast<int16_t>(-turnDirection_ * config_.escapeSpeed)};
    }
    enter(State::Search, nowMs);
    since_ = nowMs - spin_;  // now facing inwards: skip the spin and cross the ring
  }

  if (in.enemyLeft || in.enemyCenter || in.enemyRight) {
    if (state_ != State::Attack) enter(State::Attack, nowMs);
    return attack(in);
  }
  if (state_ == State::Attack) enter(State::Search, nowMs);
  return search(nowMs);
}

Motors Strategy::attack(const Inputs& in) {
  if (in.enemyLeft == in.enemyRight) return {config_.attackSpeed, config_.attackSpeed};
  turnDirection_ = in.enemyRight ? 1 : -1;  // remember the side, to search there if it escapes
  // Opponent ahead and to one side: curve while pushing. Only to one side: pivot.
  const int16_t inner =
      in.enemyCenter ? config_.steerSpeed : static_cast<int16_t>(-config_.steerSpeed);
  if (in.enemyRight) return {config_.attackSpeed, inner};
  return {inner, config_.attackSpeed};
}

// The spin time is pseudo-random because any short repeating pattern can close into a loop,
// and then the robot patrols one part of the ring without ever seeing the opponent.
Motors Strategy::search(uint32_t nowMs) {
  if (nowMs - since_ >= spin_ + config_.advanceMs) enter(State::Search, nowMs);
  if (nowMs - since_ < spin_) {
    return {static_cast<int16_t>(turnDirection_ * config_.searchSpeed),
            static_cast<int16_t>(-turnDirection_ * config_.searchSpeed)};
  }
  return {config_.searchSpeed, config_.searchSpeed};
}

}  // namespace sumo
