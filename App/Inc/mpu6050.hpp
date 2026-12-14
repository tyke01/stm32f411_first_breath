#ifndef MPU6050_HPP
#define MPU6050_HPP

#include "main.h"
#include <cstdint>

class MPU6050 {

public:
  MPU6050(I2C_HandleTypeDef *i2cHandle, uint8_t deviceAddress)
      : i2cHandle_(i2cHandle), deviceAddress_(deviceAddress) {}
  bool begin() {
    if (HAL_I2C_IsDeviceReady(i2cHandle_, deviceAddress_, 3, 100) != HAL_OK) {
      return false;
    }

    if (!writeRegister(kRegPwrMgmt1, kWakeValue)) {
      return false;
    }
    if (!writeRegister(kRegGyroConfig, kGyroRange2000)) {
      return false;
    }
    if (!writeRegister(kRegAccelConfig, kAccelRange8g)) {
      return false;
    }

    return true;
  }

  void calibrateGyro() {
    int32_t totalX = 0;
    int32_t totalY = 0;
    int32_t totalZ = 0;

    for (int i = 0; i < kCalibrationSamples; ++i) {
      HAL_I2C_Mem_Read(i2cHandle_, deviceAddress_, kRegGyroXHigh,
                       I2C_MEMADD_SIZE_8BIT, gyroBytes, 6, 10);
      totalX += static_cast<int16_t>(gyroBytes[0] * 256 + gyroBytes[1]);
      totalY += static_cast<int16_t>(gyroBytes[2] * 256 + gyroBytes[3]);
      totalZ += static_cast<int16_t>(gyroBytes[4] * 256 + gyroBytes[5]);
      HAL_Delay(2);
    }

    gyroBiasX_ = static_cast<int16_t>(totalX / kCalibrationSamples);
    gyroBiasY_ = static_cast<int16_t>(totalY / kCalibrationSamples);
    gyroBiasZ_ = static_cast<int16_t>(totalZ / kCalibrationSamples);
  }

  void read() {}

  int16_t gyroBiasX() const { return gyroBiasX_; }
  int16_t gyroBiasY() const { return gyroBiasY_; }
  int16_t gyroBiasZ() const { return gyroBiasZ_; }

private:
  I2C_HandleTypeDef *i2cHandle_;

  static constexpr uint8_t kRegWhoAmI = 0x75;
  static constexpr uint8_t kRegPwrMgmt1 = 0x6B;
  static constexpr uint8_t kRegGyroConfig = 0x1B;
  static constexpr uint8_t kRegAccelConfig = 0x1C;
  static constexpr uint8_t kRegAccelXHigh = 0x3B;
  static constexpr uint8_t kRegGyroXHigh = 0x43;

  static constexpr uint8_t kWakeValue = 0x00;
  static constexpr uint8_t kGyroRange2000 = 0x18;
  static constexpr uint8_t kAccelRange8g = 0x10;

  static constexpr int kCalibrationSamples = 200;

  uint8_t deviceAddress_;
  int16_t gyroBiasX_ = 0;
  int16_t gyroBiasY_ = 0;
  int16_t gyroBiasZ_ = 0;
  int16_t gyroZ_ = 0;
  int16_t gyroY_ = 0;
  int16_t gyroX_ = 0;
  int16_t accelZ_ = 0;
  int16_t accelY_ = 0;
  int16_t accelX_ = 0;
  uint8_t accelBytes[6];
  uint8_t gyroBytes[6];

  bool writeRegister(uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(i2cHandle_, deviceAddress_, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1, 100) == HAL_OK;
  }
};

#endif /* MPU6050_HPP */