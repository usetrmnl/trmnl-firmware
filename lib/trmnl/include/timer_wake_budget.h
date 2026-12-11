#pragma once

#include <atomic>

// A single ordinary timed wake can end either in recovery or a handoff to
// normal sleep, provisioning or OTA. Only one side of that race may proceed.
class TimerWakeBudget {
  enum class State { Idle, Watching, Recovering };
  std::atomic<State> state{State::Idle};

public:
  bool start(bool timerWake) {
    State expected = State::Idle;
    return timerWake && state.compare_exchange_strong(expected, State::Watching);
  }

  bool expire() {
    State expected = State::Watching;
    return state.compare_exchange_strong(expected, State::Recovering);
  }

  bool cancel() {
    State expected = State::Watching;
    return state.compare_exchange_strong(expected, State::Idle) || expected == State::Idle;
  }
};
