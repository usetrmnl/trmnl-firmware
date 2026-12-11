#pragma once

#include <log_upload_policy.h>

#if TRMNL_LOG_UPLOADS
#include <WString.h>

struct LogApiInput {
  String api_key;
  const char *log_buffer;
};

bool submitLogToApi(LogApiInput &input, const char *api_url);
#endif
