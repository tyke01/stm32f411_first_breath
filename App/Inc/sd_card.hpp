#ifndef SD_CARD_HPP
#define SD_CARD_HPP

#include "main.h"
#include <cstdint>

class SdCard {
public:
  SdCard(SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin)
      : hspi_(hspi), csPort_(csPort), csPin_(csPin) {}

  uint8_t goIdle() {
    deselect();
    for (int i = 0; i < 10; ++i) {
      transfer(0xFF);
    }

    uint8_t r1 = 0xFF;
    for (int attempt = 1; attempt <= 20; ++attempt) {
      select();
      r1 = sendCommand(0, 0, 0x95);
      deselect();

      if (attempt == 1) {
        firstReply_ = r1;
      }
      attempts_ = attempt;

      if (r1 == 0x01) {
        break;
      }
      HAL_Delay(1);
    }
    return r1;
  }
  uint8_t firstReply() const { return firstReply_; }

  int attempts() const { return attempts_; }
  bool checkVoltage() {
    select();
    cmd8R1_ = sendCommand(8, 0x000001AA, 0x87);
    for (int i = 0; i < 4; ++i) {
      r7_[i] = transfer(0xFF);
    }
    deselect();
    return cmd8R1_ == 0x01 && r7_[2] == 0x01 && r7_[3] == 0xAA;
  }

  uint8_t cmd8R1() const { return cmd8R1_; }
  uint8_t r7(int i) const { return r7_[i]; }

  bool initialise() {
    const uint32_t start = HAL_GetTick();
    acmd41Tries_ = 0;
    while (HAL_GetTick() - start < 1000) {
      ++acmd41Tries_;

      select();
      sendCommand(55, 0, 0x01);
      deselect();

      select();
      acmd41R1_ = sendCommand(41, 0x40000000, 0x01);
      deselect();

      if (acmd41R1_ == 0x00) {
        return true;
      }
      HAL_Delay(1);
    }
    return false;
  }

  bool readOcr() {
    select();
    cmd58R1_ = sendCommand(58, 0, 0x01);
    for (int i = 0; i < 4; ++i) {
      ocr_[i] = transfer(0xFF);
    }
    deselect();
    highCapacity_ = (ocr_[0] & 0x40) != 0;
    return cmd58R1_ == 0x00;
  }

  bool highCapacity() const { return highCapacity_; }
  uint8_t cmd58R1() const { return cmd58R1_; }
  uint8_t ocr(int i) const { return ocr_[i]; }
  uint8_t acmd41R1() const { return acmd41R1_; }
  int acmd41Tries() const { return acmd41Tries_; }

private:
  SPI_HandleTypeDef *hspi_;
  GPIO_TypeDef *csPort_;
  uint16_t csPin_;

  // helpers below
  uint8_t transfer(uint8_t out) {
    uint8_t in = 0xFF;
    HAL_SPI_TransmitReceive(hspi_, &out, &in, 1, 10);
    return in;
  }

  void select() { HAL_GPIO_WritePin(csPort_, csPin_, GPIO_PIN_RESET); }

  void deselect() {
    HAL_GPIO_WritePin(csPort_, csPin_, GPIO_PIN_SET);
    transfer(0xFF);
  }

  uint8_t sendCommand(uint8_t cmd, uint32_t arg, uint8_t crc) {
    transfer(0x40 | cmd);
    transfer(arg >> 24);
    transfer(arg >> 16);
    transfer(arg >> 8);
    transfer(arg);
    transfer(crc);

    uint8_t r1 = 0xFF;
    for (int i = 0; i < 10; ++i) {
      r1 = transfer(0xFF);
      if ((r1 & 0x80) == 0) {
        break;
      }
    }
    return r1;
  }
  uint8_t firstReply_ = 0xFF;
  int attempts_ = 0;
  uint8_t cmd8R1_ = 0xFF;
  uint8_t r7_[4] = {};
  uint8_t acmd41R1_ = 0xFF;
  int acmd41Tries_ = 0;
  uint8_t cmd58R1_ = 0xFF;
  uint8_t ocr_[4] = {};
  bool highCapacity_ = false;
};

#endif /* SD_CARD_HPP */