#pragma once

/**
 * @file board_generic_s3.h
 * @brief HAL template for a generic community ESP32-S3 board + SPI TFT + I2C IMU.
 *
 * Customize these pins to match your wiring.
 */

namespace hal {

static constexpr const char* BOARD_NAME = "Generic ESP32-S3";

// --- I2C Bus (e.g., MPU6050 / QMI8658 / ICM-42688-P) ---
static constexpr int PIN_I2C_SDA        = 8;
static constexpr int PIN_I2C_SCL        = 9;
static constexpr uint8_t IMU_I2C_ADDR   = 0x68;

// --- SPI Display & Touch (ILI9341 + XPT2046) ---
static constexpr int PIN_TFT_MOSI       = 11;
static constexpr int PIN_TFT_SCLK       = 12;
static constexpr int PIN_TFT_MISO       = 13;
static constexpr int PIN_TFT_CS         = 10;
static constexpr int PIN_TFT_DC         = 14;
static constexpr int PIN_TFT_RST        = 21;
static constexpr int PIN_TFT_BL         = 45;
static constexpr int PIN_TOUCH_CS       = 47;

static constexpr int TFT_WIDTH          = 320;
static constexpr int TFT_HEIGHT         = 240;
static constexpr uint32_t TFT_SPI_HZ    = 40000000;
static constexpr uint32_t TOUCH_SPI_HZ  = 2500000;

// --- Optional Physical / Capacitive Buttons (-1 if unused) ---
static constexpr bool HAS_CAP_TOUCHPAD  = false;
static constexpr int  NUM_TOUCH_KEYS    = 4;
static constexpr int  PIN_TOUCH_HOME    = -1;
static constexpr int  PIN_TOUCH_SAVE    = -1;
static constexpr int  PIN_TOUCH_PLAY    = -1;
static constexpr int  PIN_TOUCH_IMU     = -1;

} // namespace hal
