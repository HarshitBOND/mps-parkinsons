// ESP32-S3 DevKit WROOM-1 N16R8 pin map. Single source of truth: keep hardware/WIRING.md in sync.
//
// NEVER use: GPIO 0, 3, 45, 46 (strapping) | 19, 20 (USB D-/D+) | 26-32 (flash)
//            33-37 (octal PSRAM on N16R8) | 43, 44 (UART0 used by the USB-UART bridge).
// ADC: only ADC1 (GPIO 1-10). ADC2 is unusable while Wi-Fi/BLE runs.
#pragma once

namespace pins {

// Shared SPI bus (FSPI IOMUX pins): BMI160 + 3x MT6835.
constexpr int SPI_SCK = 12;
constexpr int SPI_MOSI = 11;
constexpr int SPI_MISO = 13;
constexpr int CS_IMU = 10;
constexpr int CS_ENC[3] = {14, 21, 47};

// SimpleFOCMini drivers: IN1, IN2, IN3, EN.
constexpr int M_IN[3][3] = {{4, 5, 6}, {15, 16, 17}, {39, 40, 41}};
constexpr int M_EN[3] = {7, 18, 42};

// Analog (ADC1).
constexpr int HEAD_ID_ADC = 1;  // 10k pull-up to 3V3 on the handle side, R_id to GND in the head
constexpr int VBAT_ADC = 2;     // 100k (top) / 22k (bottom) divider from the BMS output

// User interface.
constexpr int BTN_A = 8;        // start/stop, long = POSE.  To GND, internal pull-up.
constexpr int BTN_B = 9;        // long = recalibrate, short = battery. To GND, internal pull-up.
constexpr int RGB_LED = 48;     // onboard WS2812 (DevKitC-1 v1.0 = 48, v1.1 = 38)

}  // namespace pins

// Motor / sensor constants.
constexpr int kPolePairs = 7;            // 2805 gimbal motor: 12N14P -> 7 pole pairs
constexpr float kVbatDivider = 122.0f / 22.0f;

// IMU mounting: how the BMI160 axes map onto the handle frame
// (handle x = along the handle towards the head, z = up when held normally).
// Edit to match how the GY-BMI160 board is glued into the handle.
constexpr int kImuAxis[3] = {0, 1, 2};     // handle axis i <- imu axis kImuAxis[i]
constexpr float kImuSign[3] = {1, 1, 1};
