#ifndef ACAR_LIDAR_RADIO_LEASE_H
#define ACAR_LIDAR_RADIO_LEASE_H
#include <stdbool.h>
#include <stdint.h>
#include "remote_control.h"

#define LIDAR_RADIO_LEASE_MS 3000U
typedef struct {
  RemoteControlServer requests;
  uint32_t owner, token, renewed_ms;
  bool active;
} LidarRadioLease;
typedef enum { LIDAR_RADIO_NONE, LIDAR_RADIO_START, LIDAR_RADIO_STOP,
               LIDAR_RADIO_RENEW } LidarRadioAction;

/* Independent sensor lease: never arms, stops, renews or owns vehicle motion.
 * A duplicate request returns its cached result without extending this lease. */
AcControlResult LidarRadioLease_Command(LidarRadioLease *lease,
    const AcControlCommand *command, uint32_t car_session, uint32_t boot_id,
    bool quiet, uint32_t now, LidarRadioAction *action);
void LidarRadioLease_Reply(LidarRadioLease *lease, const AcControlCommand *command,
    AcControlResult result);
bool LidarRadioLease_Expired(LidarRadioLease *lease, uint32_t now);
void LidarRadioLease_Stop(LidarRadioLease *lease);
#endif
