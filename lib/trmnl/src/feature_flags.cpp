#include <feature_flags.h>
#include <string.h>
#include <trmnl_log.h>

// Ends in a null so that the array is not empty when the list is.
static const char *const FLAG_NAMES[] = {
#define FEATURE_FLAG_NAME(id, name) name,
    FEATURE_FLAG_LIST(FEATURE_FLAG_NAME)
#undef FEATURE_FLAG_NAME
      nullptr};

static const size_t FLAG_COUNT = static_cast<size_t>(FeatureFlag::COUNT);

static uint32_t flagNamed(const char *name, size_t length) {
  for (size_t i = 0; i < FLAG_COUNT; i++) {
    if (strlen(FLAG_NAMES[i]) == length && strncmp(FLAG_NAMES[i], name, length) == 0) return 1u << i;
  }
  return 0;
}

uint32_t parseFeatureFlags(JsonArrayConst names) {
  uint32_t flags = 0;
  for (JsonVariantConst name : names) {
    const char *text = name.as<const char *>();
    if (text != nullptr) flags |= flagNamed(text, strlen(text));
  }
  return flags;
}

uint32_t parseFeatureFlags(const String &names) {
  uint32_t flags = 0;
  const char *text = names.c_str();
  while (*text != '\0') {
    size_t length = strcspn(text, " ");
    flags |= flagNamed(text, length);
    text += length;
    while (*text == ' ')
      text++;
  }
  return flags;
}

String featureFlagNames(uint32_t flags) {
  String names;
  for (size_t i = 0; i < FLAG_COUNT; i++) {
    if ((flags & (1u << i)) == 0) continue;
    if (names.length() > 0) names += " ";
    names += FLAG_NAMES[i];
  }
  return names;
}

FeatureFlags::FeatureFlags(Persistence &persistence) : persistence(persistence) {}

void FeatureFlags::load(bool safe_mode) {
  this->safe_mode = safe_mode;
  uint32_t saved = persistence.recordExists(KEY) ? parseFeatureFlags(persistence.readString(KEY, "")) : 0;
  active = safe_mode ? 0 : saved;
  if (saved == 0) return;
  if (safe_mode) {
    Log_info("Feature flags off for this wake, the last boot crashed: %s", featureFlagNames(saved).c_str());
  } else {
    Log_info("Feature flags: %s", featureFlagNames(saved).c_str());
  }
}

void FeatureFlags::apply(uint32_t flags) {
  String names = featureFlagNames(flags);
  String saved = persistence.recordExists(KEY) ? persistence.readString(KEY, "") : String("");
  if (names != saved) {
    Log_info("Feature flags from the server: %s", names.length() > 0 ? names.c_str() : "none");
    if (names.length() > 0) {
      persistence.writeString(KEY, names.c_str());
    } else {
      persistence.remove(KEY);
    }
  }
  if (!safe_mode) active = flags;
}

bool FeatureFlags::enabled(FeatureFlag flag) const { return (active & (1u << static_cast<uint8_t>(flag))) != 0; }

String FeatureFlags::names() const { return featureFlagNames(active); }
