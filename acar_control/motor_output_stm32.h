#ifndef MOTOR_OUTPUT_STM32_H
#define MOTOR_OUTPUT_STM32_H

#include <stdbool.h>
#include <stdint.h>

/* Channel order is LF, RF, LB, RB. Init requires HCLK=PCLK2=64 MHz. */
bool MotorOutput_Init(void);
void MotorOutput_Sleep(void);
bool MotorOutput_Wake(void);
bool MotorOutput_SetDirection(unsigned index, bool phase_high);
bool MotorOutput_SetDuty(unsigned index, float duty);
uint8_t MotorOutput_FaultMask(void);
uint8_t MotorOutput_RawFaultMask(void);

/* Wake keeps all duties at zero until the bounded startup interval expires
 * and FaultMask samples clear nFAULT pins. FaultMask returns effective faults;
 * RawFaultMask is observational only. The caller checks faults before duty,
 * verifies standstill before changing PH, and owns timeout/explicit rearm. */

#endif
