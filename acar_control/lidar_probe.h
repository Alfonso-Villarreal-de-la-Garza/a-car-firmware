#ifndef ACAR_LIDAR_PROBE_H
#define ACAR_LIDAR_PROBE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void LidarProbe_Init(void);
bool LidarProbe_Start(uint32_t now_ms);
/* Diagnostic-only live session, bounded to sixty seconds from SCAN. A
 * nonzero session must be supplied before it can start. */
bool LidarProbe_Live(uint32_t now_ms);
void LidarProbe_SetSession(uint32_t boot_id);
bool LidarProbe_Check(uint32_t now_ms);
void LidarProbe_Stop(uint32_t now_ms);
void LidarProbe_Process(uint32_t now_ms);
void LidarProbe_RequestStatus(void);
bool LidarProbe_RequestDump(void);
bool LidarProbe_Busy(void);
size_t LidarProbe_PeekLine(char *destination, size_t capacity);
void LidarProbe_LineSent(void);

#endif
