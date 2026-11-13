#ifndef ENCODERS_STM32_H
#define ENCODERS_STM32_H

#include <stdbool.h>
#include <stdint.h>

#define ENCODER_BANK_SIZE 4U

typedef struct
{
  int64_t position;
  uint32_t read_errors;
  uint32_t sample_ms;
  float rpm;
  bool valid;
  uint16_t count;
  int16_t delta;
  uint8_t a;
  uint8_t b;
} EncoderBankReading;

/* Order is LF, RF, LB, RB. Count, delta and position are raw signed timer
 * counts. RPM alone applies the configured encoder sign. Initialization
 * records each actual counter value before calculating the first delta. */
extern EncoderBankReading encoder_readings[ENCODER_BANK_SIZE];

bool EncoderBank_Init(void);
void EncoderBank_Sample(uint32_t now_ms, float elapsed_seconds,
                        const float counts_per_rev[ENCODER_BANK_SIZE],
                        const int8_t signs[ENCODER_BANK_SIZE]);

#endif
