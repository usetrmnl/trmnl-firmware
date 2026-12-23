#pragma once

// The Home Assistant webhooks: added in the setup portal, run from the device menu.
// Stored in NVS ("data" namespace) as one JSON array.

#define WEBHOOK_MAX      5
#define WEBHOOK_NAME_LEN 20  // a menu label
#define WEBHOOK_URL_LEN  200 // fits the modem's 256 byte AT command

typedef struct {
  char name[WEBHOOK_NAME_LEN + 1];
  char url[WEBHOOK_URL_LEN + 1];
} webhook_t;

// Fills list (WEBHOOK_MAX long) and returns how many there are
int webhooks_load(webhook_t *list);

// False if the list is full, or the name or URL isn't acceptable: the name printable ASCII (the
// menu's fonts), the URL starting with http:// or https://
bool webhooks_add(const char *name, const char *url);

// Removes the webhook at index if it has that name, so a stale page can't remove another
bool webhooks_remove(int index, const char *name);
