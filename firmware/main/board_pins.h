#pragma once
#include <cstdint>
#include "driver/uart.h"

// XIAO ESP32-C3 pin map.
//   GY-87 I2C  : SDA = D4/GPIO6, SCL = D5/GPIO7   (hardware I2C, MPU6050 @ 0x68)
//   DS3231 RTC : SDA = D1/GPIO3, SCL = D2/GPIO4   (software I2C — 0x68 clashes with the MPU)
//   GPS  UART  : RX  = D7/GPIO20 (<- GPS TX); TX = D6/GPIO21 (-> GPS RX, for warm-start)
namespace motonav::board {
constexpr uint8_t kImuAddr = 0x68;
constexpr int kI2cPort = 0;  // I2C_NUM_0
constexpr int kI2cSda  = 6;  // D4
constexpr int kI2cScl  = 7;  // D5
constexpr int kRtcSda  = 3;  // D1  (software I2C)
constexpr int kRtcScl  = 4;  // D2  (software I2C)
constexpr uart_port_t kGpsUart = UART_NUM_1;
constexpr int kGpsRxGpio = 20;                 // D7  <- GPS TX
// D6/GPIO21 is wired to GPS RX for a future warm-start (UBX/PAIR aiding). Kept
// as NO_CHANGE for now (RX-only) so the firmware doesn't drive the pin yet.
constexpr int kGpsTxGpio = UART_PIN_NO_CHANGE;
}  // namespace motonav::board
