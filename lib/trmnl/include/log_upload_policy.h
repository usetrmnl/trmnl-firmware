#pragma once

// Locally managed firmware never queues or sends device logs, even during setup or a manual wake.
// Serial output is an independent, locally controlled setting.
#ifdef TRMNL_LOCAL_SERVER
#define TRMNL_LOG_UPLOADS 0
#else
#define TRMNL_LOG_UPLOADS 1
#endif
