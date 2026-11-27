#ifndef ACAR_REMOTE_CONTROL_H
#define ACAR_REMOTE_CONTROL_H
#include "../shared/AcControlProtocol/src/AcControlProtocol.h"
#include <stdbool.h>

typedef struct {
  uint32_t car_session, boot_id;
  bool running, quiet, guard;
} RemoteControlContext;
typedef struct {
  bool have_request;
  uint32_t client_session, request, retired[4];
  AcControlCommand last;
  AcControlAck ack;
} RemoteControlServer;

/* New commands are bound to both MCU epochs. Exact duplicate requests can
 * return their saved acknowledgement but can never extend a motion lease. */
AcControlResult RemoteControl_Check(RemoteControlServer *server,
    const AcControlCommand *command, const RemoteControlContext *context, bool *duplicate);
void RemoteControl_Reply(RemoteControlServer *server, const AcControlCommand *command,
    uint32_t status, uint32_t detail);
#endif
