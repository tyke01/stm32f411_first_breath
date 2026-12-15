#ifndef I2C_RECOVERY_HPP
#define I2C_RECOVERY_HPP

#include "main.h"
#include <cstdint>

inline bool i2cBusRecover(I2C_HandleTypeDef *hi2c, GPIO_TypeDef *port,
                          uint16_t sclPin, uint16_t sdaPin) {
  // parts B, C and D go here

  HAL_I2C_DeInit(hi2c);

  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = sclPin;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(port, &gpio);

  gpio.Pin = sdaPin;
  gpio.Mode = GPIO_MODE_INPUT;
  HAL_GPIO_Init(port, &gpio);

  for (int i = 0; i < 9; ++i) {
    if (HAL_GPIO_ReadPin(port, sdaPin) == GPIO_PIN_SET) {
      break; // SDA is high: the sensor has let go
    }
    HAL_GPIO_WritePin(port, sclPin, GPIO_PIN_RESET); // clock low
    HAL_Delay(1);
    HAL_GPIO_WritePin(port, sclPin, GPIO_PIN_SET); // clock high
    HAL_Delay(1);
  }
  const bool released = (HAL_GPIO_ReadPin(port, sdaPin) == GPIO_PIN_SET);
  const bool initOk = (HAL_I2C_Init(hi2c) == HAL_OK);
  return released && initOk;
}

#endif /* I2C_RECOVERY_HPP */