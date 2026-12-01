#ifdef ACAR_BMI088

#include "imu_stm32.h"
#include "stm32h7xx_hal.h"
#include <limits.h>
#include <string.h>
#ifdef ACAR_LIDAR_TIMED_STREAM
#include "imu_bus_recovery.h"
#endif

#define IMU_I2C_TIMEOUT_MS 3U
#define IMU_I2C_TIMING_64MHZ UINT32_C(0x70a31f2f)

static I2C_HandleTypeDef bus = {.Instance = I2C1};
static Bmi088 imu;
static ImuStm32Info information;
static uint32_t origin_sequence, publication_sequence;
#ifdef ACAR_LIDAR_TIMED_STREAM
static bool initializing;
static unsigned initialization_reads;

static void SclRelease(void *context, bool released)
{
  (void)context;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, released ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void SdaRelease(void *context, bool released)
{
  (void)context;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, released ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool SclHigh(void *context)
{
  (void)context;
  return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET;
}

static bool SdaHigh(void *context)
{
  (void)context;
  return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET;
}

static void RecoveryDelay(void *context, uint32_t milliseconds)
{
  (void)context;
  HAL_Delay(milliseconds);
}

static bool ClearBusBeforeInitialization(void)
{
  /* I2C1 was deinitialized/reset by the caller. Preload released output
   * values before changing pin mode, and retain open-drain throughout. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  GPIO_InitTypeDef pins = {
    .Pin = GPIO_PIN_8 | GPIO_PIN_9, .Mode = GPIO_MODE_OUTPUT_OD,
    .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW
  };
  HAL_GPIO_Init(GPIOB, &pins);
  const ImuBusRecoveryIo io = {
    .scl_release = SclRelease, .sda_release = SdaRelease,
    .scl_high = SclHigh, .sda_high = SdaHigh, .delay_ms = RecoveryDelay
  };
  ImuBusRecoveryReport report = ImuBusRecovery_Run(&io);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  pins.Mode = GPIO_MODE_AF_OD;
  pins.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &pins);
  const bool released = SclHigh(NULL) && SdaHigh(NULL);
  const bool okay = released && (report.result == IMU_BUS_RECOVERY_FREE ||
                                report.result == IMU_BUS_RECOVERY_CLEARED);
  if (report.result != IMU_BUS_RECOVERY_FREE || !okay) {
    ++information.bus_clear_attempts;
    if (okay) { ++information.bus_clear_successes; }
    else { ++information.bus_clear_failures; }
  }
  return okay;
}
#endif

static void NewOrigin(void)
{
  if (++origin_sequence == 0U) { ++origin_sequence; }
}

static bool Record(HAL_StatusTypeDef result)
{
  if (result == HAL_OK) { return true; }
  ++information.bus_errors;
  information.last_hal_error = HAL_I2C_GetError(&bus);
  return false;
}

static bool Read(void *context, uint8_t address, uint8_t reg,
                  uint8_t *bytes, size_t length)
{
  (void)context;
  if (!information.bus_initialized || length > UINT16_MAX) { return false; }
#ifdef ACAR_LIDAR_TIMED_STREAM
  if (initializing) { ++initialization_reads; }
#endif
  return Record(HAL_I2C_Mem_Read(&bus, (uint16_t)address << 1, reg,
      I2C_MEMADD_SIZE_8BIT, bytes, (uint16_t)length, IMU_I2C_TIMEOUT_MS));
}

static HAL_StatusTypeDef WriteRegister(uint8_t address, uint8_t reg, uint8_t value)
{
  // ES0392 2.19.4: controller-mode BERR does not abort the wire transfer.
  // Clear/count only that flag, and still require ACKed data and AUTOEND STOP.
  // This peripheral is owned exclusively by the foreground IMU transport.
  if (bus.State != HAL_I2C_STATE_READY || bus.Lock == HAL_LOCKED) { return HAL_BUSY; }
  bus.Lock = HAL_LOCKED;
  bus.State = HAL_I2C_STATE_BUSY_TX;
  bus.Mode = HAL_I2C_MODE_MASTER;
  bus.ErrorCode = HAL_I2C_ERROR_NONE;
  const uint32_t start = HAL_GetTick();
  const uint32_t clear_flags = I2C_ICR_STOPCF | I2C_ICR_NACKCF |
      I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF | I2C_ICR_TIMOUTCF;
  HAL_StatusTypeDef result = HAL_ERROR;
  uint32_t iterations = 0;
  while ((I2C1->ISR & I2C_ISR_BUSY) != 0U) {
    if ((uint32_t)(HAL_GetTick() - start) >= IMU_I2C_TIMEOUT_MS ||
        ++iterations >= 100000U) { goto timeout; }
  }
  I2C1->ICR = clear_flags;
  I2C1->ISR = I2C_ISR_TXE;
  I2C1->CR2 = ((uint32_t)address << 1) | (2U << I2C_CR2_NBYTES_Pos) |
      I2C_CR2_AUTOEND | I2C_CR2_START;
  const uint8_t message[2] = {reg, value};
  size_t sent = 0;
  for (;;) {
    uint32_t status = I2C1->ISR;
    if ((status & I2C_ISR_BERR) != 0U) {
      I2C1->ICR = I2C_ICR_BERRCF;
      ++information.berr_cleared;
    }
    if ((status & I2C_ISR_NACKF) != 0U) { bus.ErrorCode |= HAL_I2C_ERROR_AF; }
    if ((status & I2C_ISR_ARLO) != 0U) { bus.ErrorCode |= HAL_I2C_ERROR_ARLO; }
    if ((status & I2C_ISR_OVR) != 0U) { bus.ErrorCode |= HAL_I2C_ERROR_OVR; }
    if ((status & I2C_ISR_TIMEOUT) != 0U) { bus.ErrorCode |= HAL_I2C_ERROR_TIMEOUT; }
    if (bus.ErrorCode != HAL_I2C_ERROR_NONE) { break; }
    if ((status & I2C_ISR_STOPF) != 0U) {
      if (sent != sizeof(message)) { bus.ErrorCode = HAL_I2C_ERROR_SIZE; break; }
      if ((status & I2C_ISR_BUSY) == 0U &&
          (GPIOB->IDR & (GPIO_PIN_8 | GPIO_PIN_9)) == (GPIO_PIN_8 | GPIO_PIN_9)) {
        result = HAL_OK;
        break;
      }
    }
    if ((status & I2C_ISR_TXIS) != 0U && sent < sizeof(message)) {
      I2C1->TXDR = message[sent++];
    }
    if ((uint32_t)(HAL_GetTick() - start) >= IMU_I2C_TIMEOUT_MS ||
        ++iterations >= 100000U) { goto timeout; }
  }
  goto finish;
timeout:
  bus.ErrorCode |= HAL_I2C_ERROR_TIMEOUT;
  result = HAL_TIMEOUT;
finish:
  if (result != HAL_OK) {
    // A failed transaction never becomes a successful sensor write. Reset
    // only our I2C controller, so a later explicit RETRY can recover the bus.
    CLEAR_BIT(I2C1->CR1, I2C_CR1_PE);
  }
  I2C1->ICR = clear_flags;
  I2C1->CR2 = 0;
  I2C1->ISR = I2C_ISR_TXE;
  SET_BIT(I2C1->CR1, I2C_CR1_PE);
  bus.State = HAL_I2C_STATE_READY;
  bus.Mode = HAL_I2C_MODE_NONE;
  bus.Lock = HAL_UNLOCKED;
  return result;
}

static bool Write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
  (void)context;
  if (!information.bus_initialized) { return false; }
  return Record(WriteRegister(address, reg, value));
}

static void Delay(void *context, uint32_t milliseconds)
{
  (void)context;
  HAL_Delay(milliseconds);
}

#ifdef ACAR_LIDAR_TIMED_STREAM
static bool InitializeOnce(void)
#else
bool ImuStm32_Init(void)
#endif
{
#ifndef ACAR_LIDAR_TIMED_STREAM
  NewOrigin();
#endif
  information.bus_initialized = false;
  memset(&imu, 0, sizeof(imu));
  imu.sample.fault = BMI088_FAULT_IO;
  (void)HAL_I2C_DeInit(&bus);
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C123_CONFIG(RCC_I2C123CLKSOURCE_HSI);
  __HAL_RCC_I2C1_CLK_ENABLE();
  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();
  // This HAL revision's generic frequency query has no I2C branch. Verify
  // the actual kernel selector and derive HSI from the hardware divider.
  information.kernel_hz = 0;
  if (__HAL_RCC_GET_I2C1_SOURCE() == RCC_I2C1CLKSOURCE_HSI &&
      (RCC->CR & RCC_CR_HSIRDY) != 0U) {
    information.kernel_hz = HSI_VALUE >>
        ((RCC->CR & RCC_CR_HSIDIV) >> RCC_CR_HSIDIV_Pos);
  }
  GPIO_InitTypeDef pins = {
    .Pin = GPIO_PIN_8 | GPIO_PIN_9,
    .Mode = GPIO_MODE_AF_OD, .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF4_I2C1
  };
  HAL_GPIO_Init(GPIOB, &pins);
  // HSI is 64 MHz in these targets. This timing has a base 10 us SCL
  // period before synchronization/filters: Standard-mode, at most 100 kHz.
  if (information.kernel_hz != UINT32_C(64000000)) { return false; }
#ifdef ACAR_LIDAR_TIMED_STREAM
  if (!ClearBusBeforeInitialization()) { return false; }
  if (!SclHigh(NULL) || !SdaHigh(NULL)) { return false; }
#endif
  bus.Init = (I2C_InitTypeDef){
    .Timing = IMU_I2C_TIMING_64MHZ,
    .OwnAddress1 = 0, .AddressingMode = I2C_ADDRESSINGMODE_7BIT,
    .DualAddressMode = I2C_DUALADDRESS_DISABLE, .OwnAddress2 = 0,
    .OwnAddress2Masks = I2C_OA2_NOMASK,
    .GeneralCallMode = I2C_GENERALCALL_DISABLE,
    .NoStretchMode = I2C_NOSTRETCH_DISABLE
  };
  if (!Record(HAL_I2C_Init(&bus)) ||
      !Record(HAL_I2CEx_ConfigAnalogFilter(&bus, I2C_ANALOGFILTER_ENABLE)) ||
      !Record(HAL_I2CEx_ConfigDigitalFilter(&bus, 0))) { return false; }
  information.bus_initialized = true;
  const Bmi088Bus transport = {.read = Read, .write = Write, .delay_ms = Delay};
  // The GUI uses positive angles clockwise; the sensor's upward Z axis
  // follows the right-hand convention. Verify this sign on the vehicle.
  return Bmi088_Init(&imu, &transport, 0x18, 0x68, IMU_STM32_YAW_AXIS, IMU_STM32_YAW_SIGN);
}

#ifdef ACAR_LIDAR_TIMED_STREAM
bool ImuStm32_Init(void)
{
  NewOrigin();
  initialization_reads = 0U;
  initializing = true;
  bool okay = InitializeOnce();
  initializing = false;
  /* One controlled retry only for the observed first-read ARLO/SDA-low
   * failure. A bus clear is never sensor success: IDs and configuration must
   * pass again. Historical bus error/recovery counters are not cleared. */
  if (!okay && initialization_reads == 1U && imu.sample.read_errors == 1U &&
      imu.sample.write_errors == 0U &&
      (information.last_hal_error & HAL_I2C_ERROR_ARLO) != 0U && !SdaHigh(NULL)) {
    initialization_reads = 0U;
    initializing = true;
    okay = InitializeOnce();
    initializing = false;
  }
  return okay;
}
#endif

void ImuStm32_Process(void)
{
  if (information.bus_initialized) { (void)Bmi088_Poll(&imu, HAL_GetTick()); }
}

bool ImuStm32_Calibrate(void)
{
  bool accepted = Bmi088_StartCalibration(&imu, HAL_GetTick());
  if (accepted) { NewOrigin(); }
  return accepted;
}

bool ImuStm32_Zero(void)
{
  bool accepted = Bmi088_ZeroYaw(&imu, HAL_GetTick());
  if (accepted) { NewOrigin(); }
  return accepted;
}

AcImuFrame ImuStm32_Frame(uint32_t boot_id, uint32_t now_ms)
{
  Bmi088Sample sample = Bmi088_GetSample(&imu, now_ms);
  return ImuStm32_MakeFrame(&sample, boot_id, origin_sequence,
                            ++publication_sequence, now_ms);
}

Bmi088Sample ImuStm32_Sample(void)
{
  return Bmi088_GetSample(&imu, HAL_GetTick());
}

ImuStm32Info ImuStm32_Info(void)
{
  ImuStm32Info copy = information;
  copy.scl = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET;
  copy.sda = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET;
  return copy;
}

#endif
