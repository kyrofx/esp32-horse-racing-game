#pragma once

#include <Arduino.h>

#include "MotorTrial.h"

namespace race {
namespace board {

#if defined(ARDUINO_NANO_ESP32)
constexpr uint8_t kPlayer = 2;
constexpr const char* kName = "Arduino Nano ESP32";
constexpr uint8_t kLeds[] = {D2, D3, D4, D5};
constexpr uint8_t kOledAddress = 0x3D;
constexpr bool kRotateOled180 = false;
constexpr uint8_t kOledHeight = 64;
constexpr uint8_t kSda = A4, kScl = A5, kTrig = A2, kEcho = A3;
constexpr uint8_t kUartTx = D8, kUartRx = D9;
constexpr uint8_t kDirection[2][2] = {{D6, D7}, {D10, D11}};
constexpr uint8_t kEnables[] = {D12, A0};
constexpr uint8_t kMotorRmt[] = {0, 1};
constexpr uint8_t kSonarRmt = 2;

constexpr BenchSetup kBench = {
    false,
    0,
    0,
    {
        {"", 0, 0, 0},
        {"", 0, 0, 0},
    }};
#elif defined(ARDUINO_NodeMCU_32S)
constexpr uint8_t kPlayer = 1;
constexpr const char* kName = "NodeMCU-32S";
constexpr uint8_t kLeds[] = {25, 26, 27, 32};
constexpr uint8_t kOledAddress = 0x3C;
constexpr bool kRotateOled180 = false;
constexpr uint8_t kOledHeight = 64;
constexpr uint8_t kButtons[] = {35, 34, 36, 39, 16, 17, 18, 19};
constexpr uint8_t buttonMode(uint8_t gpio) {
  return gpio >= 34 ? INPUT : INPUT_PULLUP;
}
constexpr uint8_t kSda = 21, kScl = 22, kTrig = 23, kEcho = 33;
constexpr uint8_t kUartTx = 13, kUartRx = 14;
constexpr uint8_t kSonarRmt = 0;
#else
#error Select the NodeMCU-32S or Arduino Nano ESP32 PlatformIO environment.
#endif

constexpr uint8_t kOledWidth = 128;
constexpr uint8_t kLedOn = HIGH, kLedOff = LOW;
constexpr uint8_t kButtonPressed = LOW;
constexpr size_t kUartTxBuffer = 256;
constexpr uint8_t kUartReadBudget = 96;
static_assert(kOledHeight == 32 || kOledHeight == 64, "Use a 128x32 or 128x64 SSD1306");
}
}
