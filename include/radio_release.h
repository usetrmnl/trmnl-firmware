#pragma once

// A timer refresh can finish more than once (cache path, decode error, outer result handler).
// Keep this in regular RAM so the next boot starts with a fresh network session.
class RadioRelease {
public:
  bool closed() const { return finished; }

  template <typename Stop> void finish(bool scheduled, bool interactive, bool firmwarePending, Stop stop) {
    if (finished || !scheduled || interactive || firmwarePending) return;
    finished = true;
    stop();
  }

private:
  bool finished = false;
};
