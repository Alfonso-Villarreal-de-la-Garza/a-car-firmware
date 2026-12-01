#ifndef ACAR_FIRMWARE_INFO_H
#define ACAR_FIRMWARE_INFO_H
#include <stddef.h>

namespace AcarFirmware {
static constexpr unsigned kEspNowVersion=38U;
static constexpr unsigned kWifiVersion=19U;
static constexpr unsigned kEspNowStmBaud=460800U;
static constexpr unsigned kWifiStmBaud=115200U;
// Worst-case JSON addition ,"esp_version":<uint32>, including future values.
static constexpr size_t kBootVersionJsonBound=32U;
}
#endif
