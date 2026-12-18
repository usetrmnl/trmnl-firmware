#include "api_types.h"

ApiSetupResponse parseResponse_apiSetup(String &payload);
ApiDisplayResponse parseResponse_apiDisplay(String &payload);

// Only an authenticated, newer OTA may pass the local maintenance filter.
// false means an API error, including the legacy JSON 500 reset command.
bool restrictLocalDisplayResponse(ApiDisplayResponse &response, bool authenticatedUpdate = false);

// Canonicalize the signed message only for a direct, content-addressed URL.
String localOtaMessage(const ApiDisplayResponse &response, const String &baseUrl, uint32_t currentRelease);
