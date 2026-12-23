#pragma once

/**
 * @file board_intellar_engine.h
 * @brief HAL pinout & hardware definitions for Intellar Engine (ESP32-S3-N8R8).
 */

namespace hal {

static constexpr const char* BOARD_NAME = "Intellar Engine (ESP32-S3-N8R8)";

// --- I2C Bus (IMU QMI8658 / ICM-42688-P, OLED, ToF) ---
static constexpr int PIN_I2C_SDA        = 18;
static constexpr int PIN_I2C_SCL        = 8;
static constexpr uint8_t IMU_I2C_ADDR   = 0x6A;  // QMI8658 primary address (0x6B secondary)

// --- SPI Display & Touch (peri_ecran_touch: ILI9341 + XPT2046) ---
static constexpr int PIN_TFT_MOSI       = 11;
static constexpr int PIN_TFT_SCLK       = 12;
static constexpr int PIN_TFT_MISO       = 9;
static constexpr int PIN_TFT_CS         = 47;
static constexpr int PIN_TFT_DC         = 13;
static constexpr int PIN_TFT_RST        = 14;
static constexpr int PIN_TFT_BL         = 46;
static constexpr int PIN_TOUCH_CS       = 48;

static constexpr int TFT_WIDTH          = 320;
static constexpr int TFT_HEIGHT         = 240;
static constexpr uint32_t TFT_SPI_HZ    = 80000000;
static constexpr uint32_t TOUCH_SPI_HZ  = 2500000;

// --- Capacitive Touchpad Shortcuts (peri_touchpad: 4 keys) ---
static constexpr bool HAS_CAP_TOUCHPAD  = true;
static constexpr int  NUM_TOUCH_KEYS    = 4;
static constexpr int  PIN_TOUCH_HOME    = 4;   // Key 0: Home
static constexpr int  PIN_TOUCH_SAVE    = 5;   // Key 1: Save waypoint
static constexpr int  PIN_TOUCH_PLAY    = 6;   // Key 2: Play / Pause sequence
static constexpr int  PIN_TOUCH_IMU     = 7;   // Key 3: Hold for IMU teleop

} // namespace hal
