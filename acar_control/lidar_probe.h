#ifndef ACAR_LIDAR_PROBE_H
#define ACAR_LIDAR_PROBE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef ACAR_LIDAR_TIMED_STREAM
#include "../shared/AcLidarProtocol/src/AcLidarProtocol.h"
#endif

void LidarProbe_Init(void);
bool LidarProbe_Start(uint32_t now_ms);
/* Live session, bounded to sixty seconds from SCAN. A nonzero session is
 * required. The command caller checks standstill before starting; the
 * diagnostic profile independently locks all vehicle motor outputs. */
bool LidarProbe_Live(uint32_t now_ms);
#ifdef ACAR_LIDAR_TIMED_STREAM
/* Separate leased mode. Caller must stop on its independent sensor lease
 * expiration; this mode never authorizes or renews vehicle motion. */
bool LidarProbe_RemoteLive(uint32_t now_ms);
bool LidarProbe_CopyCloud(AcLidarCloud *cloud);
void LidarProbe_RadioStatus(AcLidarStatus *status, uint32_t now_ms, uint32_t token);
#endif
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
