#include "lidar_radio_lease.h"

void LidarRadioLease_Stop(LidarRadioLease *lease)
{
  if (!lease) return;
  lease->active = false;
  lease->owner = lease->token = 0U;
}

bool LidarRadioLease_Expired(LidarRadioLease *lease, uint32_t now)
{
  if (!lease || !lease->active || now - lease->renewed_ms < LIDAR_RADIO_LEASE_MS)
    return false;
  LidarRadioLease_Stop(lease);
  return true;
}

void LidarRadioLease_Reply(LidarRadioLease *lease, const AcControlCommand *command,
    AcControlResult result)
{
  if (!lease || !command) return;
  if (result != AC_CONTROL_OK && command->op == AC_CONTROL_LIDAR_START)
    LidarRadioLease_Stop(lease);
  RemoteControl_Reply(&lease->requests, command, result, lease->token);
}

AcControlResult LidarRadioLease_Command(LidarRadioLease *lease,
    const AcControlCommand *command, uint32_t car_session, uint32_t boot_id,
    bool quiet, uint32_t now, LidarRadioAction *action)
{
  if (action) *action = LIDAR_RADIO_NONE;
  if (!lease || !command || !action || command->op < AC_CONTROL_LIDAR_START ||
      command->op > AC_CONTROL_LIDAR_RENEW) return AC_CONTROL_FORMAT;
  if (!AcControl_ValidCommand(command)) return AC_CONTROL_FORMAT;
  if (!car_session || !boot_id || command->car_session != car_session || command->boot_id != boot_id)
    return AC_CONTROL_IDENTITY;
  if (command->op == AC_CONTROL_LIDAR_STOP) {
    LidarRadioLease_Stop(lease); *action = LIDAR_RADIO_STOP; return AC_CONTROL_OK;
  }
  if (lease->active && now - lease->renewed_ms >= LIDAR_RADIO_LEASE_MS) {
    LidarRadioLease_Stop(lease); *action = LIDAR_RADIO_STOP; return AC_CONTROL_STATE;
  }
  /* Renew cannot change client ownership, including after expiration. */
  if (command->op == AC_CONTROL_LIDAR_RENEW &&
      (!lease->active || lease->owner != command->client_session || lease->token != command->a))
    return AC_CONTROL_STATE;
  RemoteControlContext context = {car_session, boot_id, lease->active, quiet, false};
  bool duplicate = false;
  AcControlResult result = RemoteControl_Check(&lease->requests, command, &context, &duplicate);
  if (duplicate || result != AC_CONTROL_OK) return result;
  if (command->op == AC_CONTROL_LIDAR_START) {
    if (lease->active || !quiet) result = AC_CONTROL_BUSY;
    else {
      lease->active = true; lease->owner = command->client_session;
      lease->token = command->a; lease->renewed_ms = now; *action = LIDAR_RADIO_START;
    }
  } else {
    lease->renewed_ms = now; *action = LIDAR_RADIO_RENEW;
  }
  RemoteControl_Reply(&lease->requests, command, result, lease->token);
  return result;
}
