#include "app.h"
#include "bouncer.hpp"
#include "main.h"
#include "periodic_timer.hpp"
#include "servo.hpp"
#include "usbd_cdc_if.h"
#include <cstdint>
#include <cstdio>

constexpr int32_t kPwmMax = 1000; // TIM3 ARR (999) + 1, set in CubeMX
constexpr int32_t kPwmMin = 0;
constexpr int32_t kPwmStep = 10;
constexpr int32_t kServoStepUs = 10;
constexpr int32_t kServoMinUs = 1000;
constexpr int32_t kServoMaxUs = 2000;
constexpr uint16_t kMpuAddr = 0x68 << 1;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr uint8_t kRegAccelXHigh = 0x3B;
static uint8_t accelBytes[6];
static int16_t accelZ = 0;
static int16_t accelY = 0;
static int16_t accelX = 0;

constexpr uint8_t kRegGyroXHigh = 0x43;
static uint8_t gyroBytes[6];
static int16_t gyroZ = 0;
static int16_t gyroY = 0;
static int16_t gyroX = 0;

constexpr uint8_t kPwrMgmt1Addr = 0x6B;

constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;

constexpr int kCalibrationSamples = 200;

static int32_t gyroBiasX = 0;
static int32_t gyroBiasY = 0;
static int32_t gyroBiasZ = 0;

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim2;
extern I2C_HandleTypeDef hi2c1;

static uint8_t txBuf[128];
static volatile uint8_t txStatus;
static uint8_t whoAmI = 0;
static HAL_StatusTypeDef readyStatus = HAL_OK;

static Bouncer brightnessBouncer(kPwmMin, kPwmMax, kPwmStep);
static Bouncer sweepBouncer(kServoMinUs, kServoMaxUs, kServoStepUs);

static PeriodicTimer blinkTimer(500);
static PeriodicTimer printTimer(200);
static PeriodicTimer fadeTimer(10);

static PeriodicTimer servoTimer(20); // 50Hz update rate for servo

static Servo servo1(&htim2, TIM_CHANNEL_2, kServoMinUs, kServoMaxUs);

void app_setup(void) {
  uint8_t kPwrMgmt1Reset = 0x00;

  uint8_t gyroRange = 0x18;
  uint8_t accelRange = 0x10;

  // Initialization code here
  blinkTimer.reset(HAL_GetTick());
  printTimer.reset(HAL_GetTick());
  fadeTimer.reset(HAL_GetTick());
  servoTimer.reset(HAL_GetTick());

  brightnessBouncer.reset(kPwmMin);
  sweepBouncer.reset(servo1.pulseUs());

  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }

  if (!servo1.start()) {
    Error_Handler();
  }

  readyStatus = HAL_I2C_IsDeviceReady(&hi2c1, kMpuAddr, 3, 100);

  HAL_I2C_Mem_Read(&hi2c1, kMpuAddr, kRegWhoAmI, I2C_MEMADD_SIZE_8BIT, &whoAmI,
                   1, 100);

  //  wake the sensor up by writing 0 to the power management register
  HAL_I2C_Mem_Write(&hi2c1, kMpuAddr, kPwrMgmt1Addr, I2C_MEMADD_SIZE_8BIT,
                    (uint8_t *)&kPwrMgmt1Reset, 1, 100);

  //  set gyro range to 2000 deg/sec
  HAL_I2C_Mem_Write(&hi2c1, kMpuAddr, kRegGyroConfig, I2C_MEMADD_SIZE_8BIT,
                    (uint8_t *)&gyroRange, 1, 100);

  // set accel range to 8g
  HAL_I2C_Mem_Write(&hi2c1, kMpuAddr, kRegAccelConfig, I2C_MEMADD_SIZE_8BIT,
                    (uint8_t *)&accelRange, 1, 100);

  // bias calibration
  int32_t totalX = 0;
  int32_t totalY = 0;
  int32_t totalZ = 0;

  for (int i = 0; i < kCalibrationSamples; ++i) {
    HAL_I2C_Mem_Read(&hi2c1, kMpuAddr, kRegGyroXHigh, I2C_MEMADD_SIZE_8BIT,
                     gyroBytes, 6, 10);
    totalX += static_cast<int16_t>(gyroBytes[0] * 256 + gyroBytes[1]);
    totalY += static_cast<int16_t>(gyroBytes[2] * 256 + gyroBytes[3]);
    totalZ += static_cast<int16_t>(gyroBytes[4] * 256 + gyroBytes[5]);
    HAL_Delay(2);
  }

  gyroBiasX = static_cast<int32_t>(totalX / kCalibrationSamples);
  gyroBiasY = static_cast<int32_t>(totalY / kCalibrationSamples);
  gyroBiasZ = static_cast<int32_t>(totalZ / kCalibrationSamples);
}

void app_loop(void) {
  // Main loop code here
  uint32_t now = HAL_GetTick();

  if (fadeTimer.expired(now)) {
    const int32_t brightness = brightnessBouncer.next();
    const int32_t duty = brightness * brightness / kPwmMax;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)duty);
  }

  if (blinkTimer.expired(now)) {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
  }

  if (printTimer.expired(now)) {
    HAL_I2C_Mem_Read(&hi2c1, kMpuAddr, kRegAccelXHigh, I2C_MEMADD_SIZE_8BIT,
                     accelBytes, 6, 10);

    HAL_I2C_Mem_Read(&hi2c1, kMpuAddr, kRegGyroXHigh, I2C_MEMADD_SIZE_8BIT,
                     gyroBytes, 6, 10);

    accelX = static_cast<int16_t>(accelBytes[0] * 256 + accelBytes[1]);
    accelY = static_cast<int16_t>(accelBytes[2] * 256 + accelBytes[3]);
    accelZ = static_cast<int16_t>(accelBytes[4] * 256 + accelBytes[5]);

    gyroX = static_cast<int16_t>(gyroBytes[0] * 256 + gyroBytes[1]);
    gyroY = static_cast<int16_t>(gyroBytes[2] * 256 + gyroBytes[3]);
    gyroZ = static_cast<int16_t>(gyroBytes[4] * 256 + gyroBytes[5]);

    gyroX = gyroX - gyroBiasX;
    gyroY = gyroY - gyroBiasY;
    gyroZ = gyroZ - gyroBiasZ;

    int len = std::snprintf(
        (char *)txBuf, sizeof(txBuf),
        "tick: %lu ready: %d who: 0x%02X ax: %d ay: %d az: "
        "%d gx: %d gy: %d gz: %d bx: %ld by: %ld bz: %ld \r\n",
        now, (int)readyStatus, (unsigned)whoAmI, accelX, accelY, accelZ, gyroX,
        gyroY, gyroZ, gyroBiasX, gyroBiasY, gyroBiasZ);
    txStatus = CDC_Transmit_FS(txBuf, len);
  }

  if (servoTimer.expired(now)) {
    const int32_t sweepUs = sweepBouncer.next();
    servo1.setPulseUs(sweepUs);
  }
}