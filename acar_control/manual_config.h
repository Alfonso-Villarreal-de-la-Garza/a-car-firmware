#ifndef MANUAL_CONFIG_H
#define MANUAL_CONFIG_H

#define FORWARD_PHASE_MASK 0x05U
#define DIRECTION_CALIBRATED 1

#ifdef ACAR_AUTONOMY
/* Provisional wheel gains last selected by the team in the GUI. */
#define MANUAL_KP 0.002f
#define MANUAL_KI 0.003f
#else
#define MANUAL_KP 0.001f
#define MANUAL_KI 0.0f
#endif
#define MANUAL_FEEDFORWARD 0.003f
#define MANUAL_DUTY_LIMIT 0.25f
#define MANUAL_RAMP_RPM_PER_SECOND 200.0f
#define MANUAL_COUNTS_PER_REVOLUTION 1132.1f

/* Provisional net-progress guard; this is not a measured-current limiter. */
#define MANUAL_RESPONSE_MIN_TARGET_RPM 40.0f
#define MANUAL_RESPONSE_MIN_RAMPED_RPM 30.0f
#define MANUAL_RESPONSE_MIN_DUTY 0.20f
#define MANUAL_RESPONSE_MIN_REVOLUTIONS 0.10f
#define MANUAL_RESPONSE_WINDOW_MS 1000U

#endif
