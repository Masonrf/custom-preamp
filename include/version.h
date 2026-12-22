#pragma once

// Preamp ESP32 Firmware Version — format: v(Major).(Minor).(Patch)
//
// IMPORTANT: Increment this version on EVERY new firmware build:
//   - Patch: bug fixes, tuning, UI/text polish
//   - Minor: new features or protocol additions
//   - Major: breaking architecture or protocol changes
#define PREAMP_FW_VERSION_MAJOR 1
#define PREAMP_FW_VERSION_MINOR 1
#define PREAMP_FW_VERSION_PATCH 2

#define PREAMP_STR_HELPER(x) #x
#define PREAMP_STR(x)        PREAMP_STR_HELPER(x)

#define PREAMP_FW_VERSION_STR \
    "v" PREAMP_STR(PREAMP_FW_VERSION_MAJOR) "." PREAMP_STR(PREAMP_FW_VERSION_MINOR) "." PREAMP_STR(PREAMP_FW_VERSION_PATCH)
