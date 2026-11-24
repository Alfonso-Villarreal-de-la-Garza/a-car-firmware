#include "../../shared/AcManualProtocol/src/AcManualProtocol.h"
#include "../../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"
#include "../../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Production report variants are S1+T1+P1 or S1+D1+P1. The host runner also
 * checks the producer's 480-byte guards and buffer-expression coupling. */
int main(void)
{
  char s_wire[AC_MANUAL_FRAME_BYTES],t_wire[AC_TELEMETRY_FRAME_BYTES];
  char d_wire[AC_DIAGNOSTIC_FRAME_BYTES],p_wire[AC_NAVIGATION_FRAME_BYTES];
  AcManualStatus s; memset(&s,0xff,sizeof(s));
  AcTelemetryWheel t; memset(&t,0,sizeof(t));
  t.seq=UINT32_MAX;t.time=UINT32_MAX;t.wheel=3;t.counts=INT64_MIN;t.ab=3;t.errors=UINT32_MAX;
  t.rpm_milli=INT32_MIN;t.duty_milli=1000;t.cpr_milli=1000000000;t.sign=-1;
  t.ref_milli=INT32_MIN;t.ramp_milli=INT32_MIN;
  t.kp_bits=t.ki_bits=t.kd_bits=UINT32_C(0x7f7fffff);
  t.state=3;t.faults=UINT32_MAX;t.drivers=15;t.valid=15;t.enabled=1;
  AcDiagnostic d;memset(&d,0,sizeof(d));
  d.boot_id=d.reset_flags=d.event_seq=d.event_ms=d.faults=UINT32_MAX;
  d.present=1;d.source=6;d.manual_reason=255;d.drivers=d.bad_feedback=d.no_response=15;
  d.live_drivers=d.current_valid=15;d.recovery_ready=1;
  for(unsigned i=0;i<4;i++){d.ref_milli[i]=d.rpm_milli[i]=INT32_MIN;d.duty_milli[i]=1000;}
  AcNavigationPose p;memset(&p,0,sizeof(p));
  p.boot_id=p.frame_seq=p.seq=p.time_ms=UINT32_MAX;p.valid=1;
  p.x_mm=p.y_mm=-1000000000;p.heading_mdeg=-180000;p.wheel_diameter_um=1000000;p.track_um=3000000;
  size_t a=AcManual_FormatStatus(s_wire,sizeof(s_wire),&s),b=AcTelemetry_FormatWheel(t_wire,sizeof(t_wire),&t);
  size_t c=AcDiagnostic_Format(d_wire,sizeof(d_wire),&d),e=AcNavigation_FormatPose(p_wire,sizeof(p_wire),&p);
  assert(a&&b&&c&&e);
  const size_t tx_buffer=AC_MANUAL_FRAME_BYTES+AC_TELEMETRY_FRAME_BYTES;
  assert(a+b+e<=480U&&a+c+e<=480U);
  assert(a+b+e<tx_buffer&&a+c+e<tx_buffer);
  /* At115200baud, 480 bytes in8N1 take41.667ms before the50ms slot. */
  assert((a+b+e)*10000U/115200U<50U&&(a+c+e)*10000U/115200U<50U);
  printf("UART maximum encoded bytes: S1=%u T1=%u D1=%u P1=%u; S+T+P=%u S+D+P=%u; gate480, buffer%u\n",
    (unsigned)a,(unsigned)b,(unsigned)c,(unsigned)e,(unsigned)(a+b+e),(unsigned)(a+c+e),(unsigned)tx_buffer);
  return 0;
}
