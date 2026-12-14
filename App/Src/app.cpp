#include "app.h"
#include "bouncer.hpp"
#include "main.h"
#include "mpu6050.hpp"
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

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim2;
extern I2C_HandleTypeDef hi2c1;

static uint8_t txBuf[128];
static volatile uint8_t txStatus;

static Bouncer brightnessBouncer(kPwmMin, kPwmMax, kPwmStep);
static Bouncer sweepBouncer(kServoMinUs, kServoMaxUs, kServoStepUs);

static PeriodicTimer blinkTimer(500);
static PeriodicTimer printTimer(200);
static PeriodicTimer fadeTimer(10);

static PeriodicTimer servoTimer(20); // 50Hz update rate for servo

static Servo servo1(&htim2, TIM_CHANNEL_2, kServoMinUs, kServoMaxUs);

static MPU6050 imu(&hi2c1, kMpuAddr);

static bool imuOk = false;

void app_setup(void) {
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
  imuOk = imu.begin();
  if (imuOk) {
    imu.calibrateGyro();
  }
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

  if (servoTimer.expired(now)) {
    const int32_t sweepUs = sweepBouncer.next();
    servo1.setPulseUs(sweepUs);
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

    gyroX = gyroX - imu.gyroBiasX();
    gyroY = gyroY - imu.gyroBiasY();
    gyroZ = gyroZ - imu.gyroBiasZ();

    int len =
        std::snprintf((char *)txBuf, sizeof(txBuf),
                      "tick: %lu ready: %d ax: %d ay: %d az: "
                      "%d gx: %d gy: %d gz: %d bx: %d by: %d bz: %d \r\n",
                      now, imuOk, accelX, accelY, accelZ, gyroX, gyroY, gyroZ,
                      imu.gyroBiasX(), imu.gyroBiasY(), imu.gyroBiasZ());
    txStatus = CDC_Transmit_FS(txBuf, len);
  }
}