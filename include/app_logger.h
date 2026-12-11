#pragma once

#include <log_upload_policy.h>

#if TRMNL_LOG_UPLOADS
void submitStoredLogs();
#else
inline void submitStoredLogs() {}
#endif
