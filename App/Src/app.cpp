#include "app.h"
#include "bouncer.hpp"
#include "cycle_counter.hpp"
#include "fatfs.h"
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

static PeriodicTimer servoTimer(20); // 50Hz update rate for servo

static SdCard sd(&hspi2, SD_CS_GPIO_Port, SD_CS_Pin);

static Servo servo1(&htim2, TIM_CHANNEL_2, kServoMinUs, kServoMaxUs);

static MPU6050 imu(&hi2c1, kMpuAddr);

static bool imuOk = false;
static bool sdReady = false;
static uint8_t sdBlock[512];
static bool blockOk = false;

static uint32_t blockSum = 0;
static uint32_t readUs = 0;
static uint32_t partStart = 0;

constexpr uint32_t kTestBlock = 1000; // inside the gap (1 .. partStart - 1)
static uint8_t testOut[512];
static uint8_t testIn[512];
static bool writeOk = false;
static bool matchOk = false;
static uint32_t writeUs = 0;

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
static FRESULT openRes = FR_NOT_READY;
static FRESULT writeRes = FR_NOT_READY;
static FRESULT closeRes = FR_NOT_READY;
static UINT bytesWritten = 0;

void app_setup(void) {
  cycleCounterInit();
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
  i2cBusRecover(&hi2c1, GPIOB, GPIO_PIN_6, GPIO_PIN_7);
  imuOk = imu.begin();
  HAL_Delay(1000);
  if (imuOk) {
    imu.calibrateGyro();
  }

  sdReady = sd.begin();
  if (sdReady) {
    const uint32_t t0 = DWT->CYCCNT;
    blockOk = sd.readBlock(0, sdBlock);
    readUs = (DWT->CYCCNT - t0) / (SystemCoreClock / 1000000);

    for (int i = 0; i < 512; ++i) {
      blockSum += sdBlock[i];
    }
    partStart = sdBlock[454] | (sdBlock[455] << 8) | (sdBlock[456] << 16) |
                (static_cast<uint32_t>(sdBlock[457]) << 24);

    if (blockOk && kTestBlock > 0 && kTestBlock < partStart) {
      for (int i = 0; i < 512; ++i) {
        testOut[i] = static_cast<uint8_t>(i * 7 + 3);
      }

      const uint32_t t1 = DWT->CYCCNT;
      writeOk = sd.writeBlock(kTestBlock, testOut);
      writeUs = (DWT->CYCCNT - t1) / (SystemCoreClock / 1000000);

      if (writeOk && sd.readBlock(kTestBlock, testIn)) {
        matchOk = (std::memcmp(testOut, testIn, 512) == 0);
      }
    }
  }

  mountRes = f_mount(&USERFatFS, USERPath, 1);

  if (mountRes == FR_OK) {
    openRes = f_open(&USERFile, "HELLO.TXT", FA_CREATE_ALWAYS | FA_WRITE);
    if (openRes == FR_OK) {
      const char msg[] = "Hello from the Black Pill!\r\n";
      writeRes = f_write(&USERFile, msg, sizeof(msg) - 1, &bytesWritten);
      closeRes = f_close(&USERFile);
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
    const bool readOk = imu.read();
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

    int len =
        std::snprintf((char *)txBuf, sizeof(txBuf),
                      "tick: %lu ok: %d rec: %lu\r\n", now, readOk, recoveries);

    if (len > 0 && len < (int)sizeof(txBuf)) {
      len += std::snprintf(
          (char *)txBuf + len, sizeof(txBuf) - len,
          "sd: %d a41: 0x%02X tries: %d c58: 0x%02X "
          "ocr: %02X %02X %02X %02X hc: %d blk: %d r1: "
          "0x%02X tok: 0x%02X sig: %02X %02X type: %02X us: "
          "%lu sum: %lu br: %lu part: %lu  wr: %d resp: 0x%02X wus: %lu match: "
          "%d fm: %d op: %d wr: %d cl: %d n: %u\r\n",
          sdReady, (unsigned)sd.acmd41R1(), sd.acmd41Tries(),
          (unsigned)sd.cmd58R1(), (unsigned)sd.ocr(0), (unsigned)sd.ocr(1),
          (unsigned)sd.ocr(2), (unsigned)sd.ocr(3), sd.highCapacity(), blockOk,
          (unsigned)sd.readR1(), (unsigned)sd.readToken(),
          (unsigned)sdBlock[510], (unsigned)sdBlock[511],
          (unsigned)sdBlock[450], readUs, blockSum,
          (unsigned long)((hspi2.Instance->CR1 >> 3) & 7), partStart, writeOk,
          sd.writeResp(), writeUs, matchOk, int(mountRes), (int)openRes,
          (int)writeRes, (int)closeRes, (unsigned)bytesWritten);
    }
    txStatus = CDC_Transmit_FS(txBuf, len);
  }
}