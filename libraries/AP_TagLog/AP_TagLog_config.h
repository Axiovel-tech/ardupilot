#pragma once

#include <AP_Logger/AP_Logger_config.h>

// only Copter builds the library; other vehicles carry the log formats unused
#ifndef AP_TAGLOG_ENABLED
#define AP_TAGLOG_ENABLED HAL_LOGGING_ENABLED
#endif
