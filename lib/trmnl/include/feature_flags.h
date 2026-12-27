#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <persistence_interface.h>
#include <stdint.h>

// Feature flags: firmware behaviour the server turns on per device, by name, in the "features"
// array of an /api/display answer. A new flag is one line here, and the code it guards asks
// featureFlags.enabled(FeatureFlag::NAME).
//
// A flag must not guard anything the check-in itself needs (Wi-Fi, the request): only an answer
// from the server turns a flag off again.
//
// CANARY changes nothing. It is only reported back, to check a rollout end to end.
#define FEATURE_FLAG_LIST(X) X(CANARY, "canary")

enum class FeatureFlag : uint8_t {
#define FEATURE_FLAG_ID(id, name) id,
  FEATURE_FLAG_LIST(FEATURE_FLAG_ID)
#undef FEATURE_FLAG_ID
    COUNT
};

// A set of flags is a bit per FeatureFlag.
static_assert(static_cast<int>(FeatureFlag::COUNT) <= 32, "a set of feature flags is 32 bits");

/// The flags named in a "features" array; names this firmware does not know are left out
uint32_t parseFeatureFlags(JsonArrayConst names);
/// The flags named in a space-separated list; names this firmware does not know are left out
uint32_t parseFeatureFlags(const String &names);
/// The names of the flags in a set, separated by spaces
String featureFlagNames(uint32_t flags);

// The flags in force during this wake, and the set saved in NVS for the wakes after it. They are
// saved by name, so that a firmware update which changes the list cannot turn on another flag.
class FeatureFlags {
public:
  static constexpr const char *KEY = "features";

  explicit FeatureFlags(Persistence &persistence);

  // Puts the saved set in force. safe_mode, for a boot that follows a crash, leaves every flag
  // off during this wake: a flag that crashes the device before its check-in would otherwise
  // never let the server turn it off.
  void load(bool safe_mode);

  // The set the server sent: saved, and in force from here on unless this wake is in safe mode.
  void apply(uint32_t flags);

  // False for every flag before load().
  bool enabled(FeatureFlag flag) const;

  // Names of the flags in force, separated by spaces.
  String names() const;

private:
  Persistence &persistence;
  uint32_t active = 0;
  bool safe_mode = false;
};
