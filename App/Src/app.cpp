#include "app.h"
#include "bouncer.hpp"
#include "cycle_counter.hpp"
#include "fatfs.h"
#include "ff.h"
#include "i2c_recovery.hpp"
#include "main.h"
#include "mpu6050.hpp"
#include "periodic_timer.hpp"
#include "sd_bridge.h"
#include "sd_card.hpp"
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
constexpr int kImuBootTries = 3;
static int imuBootTries = 0;

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim2;
extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi2;

constexpr int kMaxReadFailures = 3;
static int readFailures = 0;
static uint32_t recoveries = 0;

static uint8_t txBuf[256];
static volatile uint8_t txStatus;

static Bouncer brightnessBouncer(kPwmMin, kPwmMax, kPwmStep);
static Bouncer sweepBouncer(kServoMinUs, kServoMaxUs, kServoStepUs);

static PeriodicTimer blinkTimer(500);
static PeriodicTimer printTimer(200);
static PeriodicTimer fadeTimer(10);

static PeriodicTimer logTimer(20);    // 50 Hz
static PeriodicTimer syncTimer(1000); // flush once a second
static uint32_t linesLogged = 0;
static uint32_t logErrors = 0;
static bool readOk = false; // was local in the print block

static PeriodicTimer servoTimer(20); // 50Hz update rate for servo

static SdCard sd(&hspi2, SD_CS_GPIO_Port, SD_CS_Pin);

static Servo servo1(&htim2, TIM_CHANNEL_2, kServoMinUs, kServoMaxUs);

static MPU6050 imu(&hi2c1, kMpuAddr);

static bool imuOk = false;
static bool sdReady = false;
static bool imuOkAtBoot = false;

static int logNum = -1;
static FRESULT logRes = FR_NOT_READY;

int sd_bridge_init(void) {
  sdReady = sd.begin();
  return sdReady ? 1 : 0;
}

int sd_bridge_ready(void) { return sdReady ? 1 : 0; }

int sd_bridge_read(uint8_t *buf, uint32_t sector, uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) {
    if (!sd.readBlock(sector + i, buf + i * 512)) {
      return 0;
    }
  }
  return 1;
}

int sd_bridge_write(const uint8_t *buf, uint32_t sector, uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) {
    if (!sd.writeBlock(sector + i, buf + i * 512)) {
      return 0;
    }
  }
  return 1;
}

static FRESULT mountRes = FR_NOT_READY;

void app_setup(void) {
  cycleCounterInit();
  // Initialization code here
  blinkTimer.reset(HAL_GetTick());
  printTimer.reset(HAL_GetTick());
  fadeTimer.reset(HAL_GetTick());
  servoTimer.reset(HAL_GetTick());
  logTimer.reset(HAL_GetTick());
  syncTimer.reset(HAL_GetTick());

  brightnessBouncer.reset(kPwmMin);
  sweepBouncer.reset(servo1.pulseUs());

  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }

  if (!servo1.start()) {
    Error_Handler();
  }
  for (int i = 0; i < kImuBootTries && !imuOk; ++i) {
    ++imuBootTries;
    i2cBusRecover(&hi2c1, GPIOB, GPIO_PIN_6, GPIO_PIN_7);
    imuOk = imu.begin();
    if (!imuOk) {
      HAL_Delay(100); // give the sensor time before the next try
    }
  }
  imuOkAtBoot = imuOk;
  HAL_Delay(1000);
  if (imuOk) {
    imu.calibrateGyro();
  }

  mountRes = f_mount(&USERFatFS, USERPath, 1);

  if (mountRes == FR_OK) {
    char filename[13];
    for (int n = 0; n < 1000; n++) {
      std::snprintf(filename, sizeof(filename), "LOG%03d.CSV", n);
      logRes = f_open(&USERFile, filename, FA_CREATE_NEW | FA_WRITE);
      if (logRes != FR_EXIST) { // anything except "taken" means stop
        logNum = n;
        break;
      }
    }

    if (logRes == FR_OK) {
      const char header[] = "ms,ax,ay,az,gx,gy,gz\r\n";
      UINT written = 0;
      f_write(&USERFile, header, sizeof(header) - 1, &written);
      f_sync(&USERFile); // update the size on the card, file stays open
    }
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
    int len =
        std::snprintf((char *)txBuf, sizeof(txBuf),
                      "tick: %lu ok: %d rec: %lu\r\n", now, readOk, recoveries);

    if (len > 0 && len < (int)sizeof(txBuf)) {
      len += std::snprintf(
          (char *)txBuf + len, sizeof(txBuf) - len,
          "sd: %d fm: %d log: %d lr: %d lines: %lu werr: %lu\r\n", sdReady,
          int(mountRes), logNum, int(logRes), linesLogged, logErrors);
    }

    if (len > 0 && len < (int)sizeof(txBuf)) {
      len += std::snprintf((char *)txBuf + len, sizeof(txBuf) - len,
                           "boot: %d imu: %d bias: %d %d %d\r\n", imuOkAtBoot,
                           imuOk, imu.gyroBiasX(), imu.gyroBiasY(),
                           imu.gyroBiasZ());
    }

    if (len > (int)sizeof(txBuf) - 1) {
      len = sizeof(txBuf) - 1;
    }
    txStatus = CDC_Transmit_FS(txBuf, len);
  }

  if (logTimer.expired(now)) {
    readOk = imu.read();
    if (readOk) {
      readFailures = 0;
    } else {
      ++readFailures;
      if (readFailures >= kMaxReadFailures) {
        i2cBusRecover(&hi2c1, GPIOB, GPIO_PIN_6, GPIO_PIN_7);
        imuOk = imu.begin();
        readFailures = 0;
        ++recoveries;
      }
    }

    if (readOk && logRes == FR_OK) {
      char line[64];
      const int n = std::snprintf(
          line, sizeof(line), "%lu,%d,%d,%d,%d,%d,%d\r\n", now, imu.ax(),
          imu.ay(), imu.az(), imu.gx(), imu.gy(), imu.gz());
      UINT written = 0;
      const FRESULT wr = f_write(&USERFile, line, n, &written);
      if (wr != FR_OK || written != (UINT)n) {
        ++logErrors;
      } else {
        ++linesLogged;
      }
    }
  }

  if (syncTimer.expired(now) && logRes == FR_OK) {
    if (f_sync(&USERFile) != FR_OK) {
      ++logErrors;
    }
  }
}