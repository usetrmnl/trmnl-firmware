#include "webhooks.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include <string.h>

#define WEBHOOKS_KEY "ha_webhooks"

int webhooks_load(webhook_t *list) {
  Preferences prefs;
  prefs.begin("data", true);
  String stored = prefs.getString(WEBHOOKS_KEY, "");
  prefs.end();

  JsonDocument doc;
  if (stored.length() == 0 || deserializeJson(doc, stored)) return 0;

  int count = 0;
  for (JsonObject item : doc.as<JsonArray>()) {
    if (count == WEBHOOK_MAX) break;
    strlcpy(list[count].name, item["name"] | "", sizeof(list[count].name));
    strlcpy(list[count].url, item["url"] | "", sizeof(list[count].url));
    count++;
  }
  return count;
}

static bool webhooks_save(const webhook_t *list, int count) {
  JsonDocument doc;
  JsonArray array = doc.to<JsonArray>();
  for (int i = 0; i < count; i++) {
    JsonObject item = array.add<JsonObject>();
    item["name"] = list[i].name;
    item["url"] = list[i].url;
  }
  String out;
  serializeJson(doc, out);

  Preferences prefs;
  prefs.begin("data", false);
  const bool saved = prefs.putString(WEBHOOKS_KEY, out) == out.length();
  prefs.end();
  return saved;
}

static bool name_ok(const char *name) {
  const size_t len = strlen(name);
  if (len == 0 || len > WEBHOOK_NAME_LEN) return false;
  for (size_t i = 0; i < len; i++) {
    if (name[i] < ' ' || name[i] > '~') return false;
  }
  return true;
}

static bool url_ok(const char *url) {
  const size_t len = strlen(url);
  const size_t scheme_len = strncmp(url, "http://", 7) == 0 ? 7 : strncmp(url, "https://", 8) == 0 ? 8 : 0;
  return scheme_len > 0 && len > scheme_len && len <= WEBHOOK_URL_LEN && !strchr(url, ' ');
}

bool webhooks_add(const char *name, const char *url) {
  if (!name_ok(name) || !url_ok(url)) return false;
  webhook_t list[WEBHOOK_MAX];
  const int count = webhooks_load(list);
  if (count == WEBHOOK_MAX) return false;
  strlcpy(list[count].name, name, sizeof(list[count].name));
  strlcpy(list[count].url, url, sizeof(list[count].url));
  return webhooks_save(list, count + 1);
}

bool webhooks_remove(int index, const char *name) {
  webhook_t list[WEBHOOK_MAX];
  const int count = webhooks_load(list);
  if (index < 0 || index >= count || strcmp(list[index].name, name) != 0) return false;
  for (int i = index; i < count - 1; i++)
    list[i] = list[i + 1];
  return webhooks_save(list, count - 1);
}
