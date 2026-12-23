#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>

/**
 * @file feetech_bus.h
 * @brief Low-level Feetech SCS/STS serial bus servo driver (Protocol 1.0).
 *
 * Supports PING, READ_DATA, WRITE_DATA, and high-speed SYNC_WRITE
 * for deterministic 100-200 Hz multi-axis control.
 */

namespace intellar {

enum class ServoSeries : uint8_t {
    STS_LE = 0,  // STS / SMS series: 16-bit Little-Endian (0..4095)
    SCS_BE = 1,  // SCS series:       16-bit Big-Endian    (0..1023)
};

struct ServoTelemetry {
    bool     valid       = false;
    uint16_t position    = 0;
    int16_t  speed       = 0;
    int16_t  load        = 0;
    uint8_t  voltage_dv  = 0;   // Decivolts (e.g., 120 = 12.0 V)
    uint8_t  temp_c      = 0;   // Degrees Celsius
    uint8_t  error_flags = 0;
};

class FeetechBus {
public:
    // Protocol instructions
    static constexpr uint8_t INST_PING       = 0x01;
    static constexpr uint8_t INST_READ       = 0x02;
    static constexpr uint8_t INST_WRITE      = 0x03;
    static constexpr uint8_t INST_SYNC_WRITE = 0x83;
    static constexpr uint8_t BROADCAST_ID    = 0xFE;

    // Common Feetech SCS/STS register addresses
    static constexpr uint8_t REG_MODEL_L     = 0x03;  // 2 bytes
    static constexpr uint8_t REG_TORQUE_EN   = 0x28;  // 1 byte
    static constexpr uint8_t REG_ACCEL       = 0x29;  // 1 byte (0=max, 1..254 smooth ramp)
    static constexpr uint8_t REG_GOAL_POS    = 0x2A;  // 2 bytes (+2B time, +2B speed)
    static constexpr uint8_t REG_PRESENT_POS = 0x38;  // 8 bytes block: pos(2), spd(2), load(2), volt(1), temp(1)

    explicit FeetechBus(HardwareSerial& serial);

    void begin(uint32_t baud, int rx_pin, int tx_pin);
    void end();

    void setSeries(ServoSeries series) { _series = series; }
    ServoSeries series() const { return _series; }

    uint16_t maxTicks() const { return (_series == ServoSeries::STS_LE) ? 4095 : 1023; }
    float    degPerTick() const { return (_series == ServoSeries::STS_LE) ? (360.0f / 4096.0f) : (300.0f / 1024.0f); }

    bool ping(uint8_t id, uint32_t timeout_us = 2500);
    bool readReg(uint8_t id, uint8_t reg_addr, uint8_t* out_buf, uint8_t len, uint32_t timeout_us = 3500);
    bool writeReg(uint8_t id, uint8_t reg_addr, const uint8_t* data, uint8_t len);

    bool readModel(uint8_t id, uint16_t& out_model);
    bool setTorque(uint8_t id, bool enable);
    bool setTorqueAll(const uint8_t* ids, uint8_t count, bool enable);
    bool readTelemetry(uint8_t id, ServoTelemetry& out);

    /**
     * @brief Simultaneous position command to multiple servos in a single frame.
     *
     * Writes 6 bytes per servo starting at REG_GOAL_POS (0x2A):
     *   - STS_LE: [pos_L, pos_H, time_L, time_H, speed_L, speed_H]
     *   - SCS_BE: [pos_H, pos_L, time_H, time_L, speed_H, speed_L]
     *
     * @return Duration of the TX operation in microseconds.
     */
    uint32_t syncWritePositions(const uint8_t* ids,
                                const uint16_t* positions,
                                uint8_t count,
                                uint16_t move_time_ms = 0,
                                uint16_t move_speed = 0);

    uint32_t syncWritePositionsWithSpeeds(const uint8_t* ids,
                                          const uint16_t* positions,
                                          const uint16_t* speeds,
                                          uint8_t count);

private:
    HardwareSerial& _serial;
    ServoSeries     _series      = ServoSeries::STS_LE;
    int             _rx_pin      = -1;
    int             _tx_pin      = -1;
    bool            _single_wire = false;

    void     _flushRx();
    void     _sendPacket(uint8_t id, uint8_t inst, const uint8_t* params, uint8_t param_len);
    bool     _readResponse(uint8_t expected_id, uint8_t* out_params, uint8_t expected_len,
                           uint8_t* out_err, uint32_t timeout_us);
    uint16_t _decode16(const uint8_t* b) const;
    void     _encode16(uint16_t val, uint8_t* b) const;
};

} // namespace intellar
