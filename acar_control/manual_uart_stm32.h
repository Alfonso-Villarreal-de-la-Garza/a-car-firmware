#ifndef MANUAL_UART_STM32_H
#define MANUAL_UART_STM32_H

#include "stm32h7xx_hal.h"
#include "../shared/AcManualProtocol/src/AcManualProtocol.h"
#include "../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"
#include "../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"
#include "../shared/AcImuProtocol/src/AcImuProtocol.h"
#ifdef ACAR_AUTONOMY
#include "../shared/AcControlProtocol/src/AcControlProtocol.h"
#include "../shared/AcRouteProtocol/src/AcRouteProtocol.h"
#endif

bool ManualUart_Init(void);
bool ManualUart_RxCallback(UART_HandleTypeDef *handle);
bool ManualUart_ErrorCallback(UART_HandleTypeDef *handle);
bool ManualUart_Pop(char line[AC_MANUAL_FRAME_BYTES], size_t *length);
void ManualUart_Discard(void);
bool ManualUart_TakeFault(void);
void ManualUart_Recover(void);
bool ManualUart_ReportReady(uint32_t now);
bool ManualUart_Report(const AcManualStatus *status, const AcTelemetryWheel *telemetry,
                         const AcDiagnostic *diagnostic, const AcNavigationPose *pose,
                         const AcImuFrame *imu, uint32_t now);
#ifdef ACAR_AUTONOMY
bool ManualUart_ReportExtended(const AcManualStatus *status, const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic, const AcNavigationPose *pose, const AcImuFrame *imu,
    const AcControlAck *ack, const AcControlNavigation *navigation, uint32_t now);
bool ManualUart_ReportPath(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const AcControlNavigation *navigation,
    const AcControlPath *path,uint32_t now,bool *optional_included);
bool ManualUart_ReportRoute(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const AcRouteMeta *meta,const AcRouteChunk *chunk,
    const AcNavigationCapture *capture,uint32_t now,bool *optional_included);
#ifdef ACAR_LIDAR_TIMED_STREAM
#include "../shared/AcLidarProtocol/src/AcLidarProtocol.h"
bool ManualUart_ReportLidarCloud(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const AcLidarCloud *cloud,uint32_t now,bool *optional_included);
bool ManualUart_ReportSensor(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const char *line,size_t line_length,
    uint32_t now,bool *optional_included);
#endif
#endif

#endif
