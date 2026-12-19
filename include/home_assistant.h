#pragma once

#include <webhooks.h>

// Sends the Home Assistant webhook chosen in the menu (TRMNL X)

// Remembers the webhook, for when WiFi is connected
void home_assistant_queue(const webhook_t *webhook);

// Sends a queued webhook. Returns false if none was queued.
bool home_assistant_send_pending(void);
