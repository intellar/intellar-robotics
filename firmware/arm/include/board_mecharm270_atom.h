#pragma once

#include <stdint.h>

/**
 * @file board_mecharm270_atom.h
 * @brief Hardware configuration for M5Stack Atom (ESP32-PICO-D4) on MechArm 270.
 *
 * Update SERVO_UART_TX / SERVO_UART_RX / SERVO_UART_BAUD once confirmed
 * with the `scan` command in `atom_probe`.
 */

namespace board {

// Confirmed MechArm 270 M5 servo bus UART settings (Feetech STS half-duplex @ 1 Mbps)
// Verified live on M5Stack Atom (ESP32-PICO-D4, MAC XX:XX:XX:XX:XX:XX)
static constexpr int      SERVO_UART_NUM    = 2;
static constexpr int      SERVO_UART_TX     = 21;
static constexpr int      SERVO_UART_RX     = 25;
static constexpr uint32_t SERVO_UART_BAUD   = 1000000;
static constexpr uint16_t SERVO_CENTER_TICK = 2048;  // 0.0 deg = 2048 ticks (12-bit 0..4095)

// M5Stack Atom onboard peripherals
static constexpr int      PIN_ATOM_BUTTON  = 39;
static constexpr int      PIN_ATOM_LED     = 27;

// MechArm 270 joint configuration (6 axes, IDs 1..6)
static constexpr uint8_t  NUM_JOINTS       = 6;
static constexpr uint8_t  JOINT_IDS[NUM_JOINTS] = {1, 2, 3, 4, 5, 6};
// Confirmed servo polarity vs URDF / 3D kinematics: J1, J4, J6 inverted
static constexpr float    JOINT_DIR[NUM_JOINTS] = {-1.0f, 1.0f, 1.0f, -1.0f, 1.0f, -1.0f};

// Official MechArm 270 M5 soft limits in degrees (J3 clamped >= -115 deg to protect Atom USB connector!)
static constexpr float JOINT_MIN_DEG[NUM_JOINTS] = {-160.0f, -85.0f, -115.0f, -160.0f, -100.0f, -180.0f};
static constexpr float JOINT_MAX_DEG[NUM_JOINTS] = { 160.0f,  90.0f,   45.0f,  160.0f,  100.0f,  180.0f};

// Candidate UART pin mappings on M5Stack Atom for automatic bus discovery
struct PinCandidate {
    int tx;
    int rx;
    const char* label;
};

static constexpr PinCandidate SCAN_CANDIDATES[] = {
    {22, 19, "Atom Header (TX=22, RX=19)"},
    {19, 22, "Atom Header (TX=19, RX=22)"},
    {26, 32, "Atom Grove  (TX=26, RX=32)"},
    {32, 26, "Atom Grove  (TX=32, RX=26)"},
    {21, 25, "Atom Header (TX=21, RX=25)"},
    {25, 21, "Atom Header (TX=25, RX=21)"},
    {23, 33, "Atom Header (TX=23, RX=33)"},
    {33, 23, "Atom Header (TX=33, RX=23)"},
    {21, 21, "Single-Wire Half-Duplex (GPIO 21)"},
    {22, 22, "Single-Wire Half-Duplex (GPIO 22)"},
    {25, 25, "Single-Wire Half-Duplex (GPIO 25)"},
    {26, 26, "Single-Wire Half-Duplex (GPIO 26)"},
    {32, 32, "Single-Wire Half-Duplex (GPIO 32)"},
};

static constexpr uint32_t SCAN_BAUDS[] = {1000000, 500000, 115200};

} // namespace board
