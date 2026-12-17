#ifndef SD_CARD_HPP
#define SD_CARD_HPP

#include "main.h"
#include <cstdint>
#include <cstring>

class SdCard {
public:
  SdCard(SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin)
      : hspi_(hspi), csPort_(csPort), csPin_(csPin) {}

  uint8_t firstReply() const { return firstReply_; }

  int attempts() const { return attempts_; }

  uint8_t cmd8R1() const { return cmd8R1_; }
  uint8_t r7(int i) const { return r7_[i]; }

  bool highCapacity() const { return highCapacity_; }
  uint8_t cmd58R1() const { return cmd58R1_; }
  uint8_t ocr(int i) const { return ocr_[i]; }
  uint8_t acmd41R1() const { return acmd41R1_; }
  int acmd41Tries() const { return acmd41Tries_; }

  bool readBlock(uint32_t block, uint8_t *buf) {
    select();
    readR1_ = sendCommand(17, block, 0x01);
    if (readR1_ != 0x00) {
      deselect();
      return false;
    }

    // 1. Wait for the data token (unchanged)
    const uint32_t start = HAL_GetTick();
    do {
      readToken_ = transfer(0xFF);
      if (HAL_GetTick() - start > 200) {
        deselect();
        return false;
      }
    } while (readToken_ == 0xFF);

    if (readToken_ != 0xFE) {
      deselect();
      return false;
    }

    // 2. Receive all 512 data bytes in ONE call (this replaces the old for
    // loop)
    std::memset(buf, 0xFF, 512);
    if (HAL_SPI_Receive(hspi_, buf, 512, 100) != HAL_OK) {
      deselect();
      return false;
    }

    // 3. CRC bytes, ignored (unchanged)
    transfer(0xFF);
    transfer(0xFF);
    deselect();
    return true;
  }

  uint8_t readR1() const { return readR1_; }
  uint8_t readToken() const { return readToken_; }

  bool begin() {
    if (!setClock(SPI_BAUDRATEPRESCALER_128)) {
      return false;
    }
    if (goIdle() != 0x01) {
      return false;
    }
    if (!checkVoltage()) {
      return false;
    }
    if (!initialise()) {
      return false;
    }
    if (!readOcr()) {
      return false;
    }
    if (!setClock(kFastPrescaler)) {
      return false;
    }
    return true;
  }

  bool writeBlock(uint32_t block, const uint8_t *buf) {
    select();
    writeR1_ = sendCommand(24, block, 0x01);
    if (writeR1_ != 0x00) {
      deselect();
      return false;
    }

    transfer(0xFF); // gap before the data
    transfer(0xFE); // data token

    if (HAL_SPI_Transmit(hspi_, const_cast<uint8_t *>(buf), 512, 100) !=
        HAL_OK) {
      deselect();
      return false;
    }
    transfer(0xFF); // CRC byte 1
    transfer(0xFF); // CRC byte 2

    writeResp_ = transfer(0xFF) & 0x1F;
    if (writeResp_ != 0x05) {
      deselect();
      return false;
    }

    const uint32_t start = HAL_GetTick();
    while (transfer(0xFF) == 0x00) { // card busy programming
      if (HAL_GetTick() - start > 500) {
        deselect();
        return false;
      }
    }
    deselect();
    return true;
  }
  uint8_t writeR1() const { return writeR1_; }
  uint8_t writeResp() const { return writeResp_; }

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
  bool checkVoltage() {
    select();
    cmd8R1_ = sendCommand(8, 0x000001AA, 0x87);
    for (int i = 0; i < 4; ++i) {
      r7_[i] = transfer(0xFF);
    }
    deselect();
    return cmd8R1_ == 0x01 && r7_[2] == 0x01 && r7_[3] == 0xAA;
  }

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
  uint8_t readR1_ = 0xFF;
  uint8_t readToken_ = 0xFF;
  uint8_t writeR1_ = 0xFF;
  uint8_t writeResp_ = 0xFF;

  bool setClock(uint32_t prescaler) {
    hspi_->Init.BaudRatePrescaler = prescaler;
    return HAL_SPI_Init(hspi_) == HAL_OK;
  }
  static constexpr uint32_t kFastPrescaler =
      SPI_BAUDRATEPRESCALER_8; // 48 MHz / 8 = 6 MHz
};

#endif /* SD_CARD_HPP */