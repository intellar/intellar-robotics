#pragma once

#include <stdint.h>
#include <stddef.h>

/**
 * @file intellar_protocol.h
 * @brief Shared binary protocol between Intellar Engine (Teach Pendant),
 *        MechArm 270 (Arm Firmware), and PC SDK (ESP-NOW & USB).
 */

namespace intellar {
namespace protocol {

static constexpr uint8_t  MAGIC_0          = 0xAA;
static constexpr uint8_t  MAGIC_1          = 0x55;
static constexpr uint8_t  PROTOCOL_VERSION = 1;
static constexpr uint8_t  NUM_JOINTS       = 6;

enum class MsgType : uint8_t {
    PING            = 0x01,
    PONG            = 0x02,
    ESTOP           = 0x03,
    TORQUE_ENABLE   = 0x04,

    CMD_JOINTS      = 0x10,  // Target joint angles (deg * 100) + speed/duration
    CMD_CARTESIAN   = 0x11,  // Target XYZ (mm * 10) + RPY (deg * 100)
    CMD_JOG_JOINT   = 0x12,  // Velocity jog in joint space (deg/s * 100)
    CMD_JOG_CART    = 0x13,  // Velocity jog in Cartesian space / IMU teleop
    CMD_HOME        = 0x14,  // Move smoothly to home pose

    TELEMETRY       = 0x20,  // Joint angles, loads, temps, arm state
    ACK             = 0x21,
    ERROR           = 0x22,
};

enum class ArmState : uint8_t {
    IDLE            = 0,
    MOVING          = 1,
    JOGGING         = 2,
    ESTOP_ACTIVE    = 3,
    FAULT_LIMIT     = 4,
    FAULT_BUS       = 5,
};

#pragma pack(push, 1)

struct PacketHeader {
    uint8_t  magic[2];       // MAGIC_0, MAGIC_1
    uint8_t  version;        // PROTOCOL_VERSION
    uint8_t  type;           // MsgType
    uint16_t seq;            // Rolling sequence number
    uint8_t  payload_len;    // Bytes following header (excluding CRC16)
};

struct CmdTorquePayload {
    uint8_t  enable;         // 0 = release, 1 = hold
    uint8_t  joint_mask;     // Bitmask (0x3F = all 6 joints)
};

struct CmdJointsPayload {
    int16_t  angles_cdeg[NUM_JOINTS];  // Centi-degrees (e.g. 9000 = 90.00 deg)
    uint16_t duration_ms;              // Desired move time (0 = auto from max speed)
    uint8_t  profile;                  // 0 = S-curve, 1 = quintic, 2 = direct (100Hz streaming)
};

struct CmdCartesianPayload {
    int16_t  x_dmm;          // Deci-millimeters (0.1 mm)
    int16_t  y_dmm;
    int16_t  z_dmm;
    int16_t  roll_cdeg;      // Centi-degrees (0.01 deg)
    int16_t  pitch_cdeg;
    int16_t  yaw_cdeg;
    uint16_t duration_ms;
    uint8_t  profile;
};

struct CmdJogJointPayload {
    int16_t  vel_cdeg_s[NUM_JOINTS];   // Joint velocities in 0.01 deg/s
};

struct CmdJogCartPayload {
    int16_t  vx_dmm_s;       // Linear velocity in 0.1 mm/s
    int16_t  vy_dmm_s;
    int16_t  vz_dmm_s;
    int16_t  wx_cdeg_s;      // Angular velocity in 0.01 deg/s
    int16_t  wy_cdeg_s;
    int16_t  wz_cdeg_s;
};

struct TelemetryPayload {
    uint8_t  state;                    // ArmState
    uint8_t  torque_mask;              // Bitmask of enabled joints
    int16_t  angles_cdeg[NUM_JOINTS];  // Current joint angles (0.01 deg)
    int16_t  load_permille[NUM_JOINTS];// Servo load (-1000..+1000)
    uint8_t  temp_c[NUM_JOINTS];       // Servo temperatures (°C)
    uint16_t bus_voltage_mv;           // Supply voltage (mV)
    uint16_t loop_time_us;             // Last control loop duration (µs)
};

#pragma pack(pop)

/**
 * @brief CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
 */
inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

} // namespace protocol
} // namespace intellar
