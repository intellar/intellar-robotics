#include "feetech_bus.h"
#include <driver/uart.h>

namespace intellar {

FeetechBus::FeetechBus(HardwareSerial& serial)
    : _serial(serial) {}

void FeetechBus::begin(uint32_t baud, int rx_pin, int tx_pin) {
    _rx_pin = rx_pin;
    _tx_pin = tx_pin;
    _single_wire = (rx_pin == tx_pin);

    _serial.end();
    _serial.setRxBufferSize(256);
    _serial.begin(baud, SERIAL_8N1, _rx_pin, _tx_pin);
    _flushRx();
}

void FeetechBus::end() {
    _serial.end();
}

void FeetechBus::_flushRx() {
    while (_serial.available() > 0) {
        _serial.read();
    }
}

uint16_t FeetechBus::_decode16(const uint8_t* b) const {
    if (_series == ServoSeries::STS_LE) {
        return static_cast<uint16_t>(b[0]) | (static_cast<uint16_t>(b[1]) << 8);
    }
    return (static_cast<uint16_t>(b[0]) << 8) | static_cast<uint16_t>(b[1]);
}

void FeetechBus::_encode16(uint16_t val, uint8_t* b) const {
    if (_series == ServoSeries::STS_LE) {
        b[0] = static_cast<uint8_t>(val & 0xFF);
        b[1] = static_cast<uint8_t>((val >> 8) & 0xFF);
    } else {
        b[0] = static_cast<uint8_t>((val >> 8) & 0xFF);
        b[1] = static_cast<uint8_t>(val & 0xFF);
    }
}

void FeetechBus::_sendPacket(uint8_t id, uint8_t inst, const uint8_t* params, uint8_t param_len) {
    uint8_t buf[96];
    const uint8_t length = static_cast<uint8_t>(param_len + 2);
    if (length + 4 > sizeof(buf)) {
        return;
    }

    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = length;
    buf[4] = inst;

    uint16_t sum = id + length + inst;
    for (uint8_t i = 0; i < param_len; ++i) {
        buf[5 + i] = params[i];
        sum += params[i];
    }
    buf[5 + param_len] = static_cast<uint8_t>(~sum & 0xFF);

    const size_t total = 6 + param_len;
    _flushRx();
    _serial.write(buf, total);
    _serial.flush();

    // On half-duplex buses where TX is electrically tied to RX, discard our own echo.
    if (_single_wire) {
        const uint32_t t0 = micros();
        size_t echoed = 0;
        while (echoed < total && (micros() - t0) < 1000) {
            if (_serial.available()) {
                _serial.read();
                ++echoed;
            }
        }
    }
}

bool FeetechBus::_readResponse(uint8_t expected_id, uint8_t* out_params, uint8_t expected_len,
                               uint8_t* out_err, uint32_t timeout_us) {
    const uint32_t start = micros();
    uint8_t state = 0;
    uint8_t id = 0;
    uint8_t len = 0;
    uint8_t err = 0;
    uint8_t param_idx = 0;
    uint8_t param_count = 0;
    uint16_t sum = 0;

    while ((micros() - start) < timeout_us) {
        if (!_serial.available()) {
            continue;
        }
        const uint8_t byte = static_cast<uint8_t>(_serial.read());

        switch (state) {
            case 0:
                if (byte == 0xFF) state = 1;
                break;
            case 1:
                if (byte == 0xFF) state = 2;
                else state = 0;
                break;
            case 2:
                if (byte == 0xFF) break;  // Ignore extra 0xFF preamble bytes
                id = byte;
                sum = id;
                state = 3;
                break;
            case 3:
                len = byte;
                if (len < 2 || len > 64) {
                    state = 0;
                    break;
                }
                sum += len;
                param_count = static_cast<uint8_t>(len - 2);
                param_idx = 0;
                state = 4;
                break;
            case 4:
                err = byte;
                sum += err;
                state = (param_count > 0) ? 5 : 6;
                break;
            case 5:
                if (out_params && param_idx < expected_len) {
                    out_params[param_idx] = byte;
                }
                sum += byte;
                if (++param_idx >= param_count) {
                    state = 6;
                }
                break;
            case 6: {
                const uint8_t expected_cksum = static_cast<uint8_t>(~sum & 0xFF);
                if (byte == expected_cksum && id == expected_id && param_count >= expected_len) {
                    if (out_err) *out_err = err;
                    return true;
                }
                state = 0;
                break;
            }
        }
    }
    return false;
}

bool FeetechBus::ping(uint8_t id, uint32_t timeout_us) {
    _sendPacket(id, INST_PING, nullptr, 0);
    return _readResponse(id, nullptr, 0, nullptr, timeout_us);
}

bool FeetechBus::readReg(uint8_t id, uint8_t reg_addr, uint8_t* out_buf, uint8_t len, uint32_t timeout_us) {
    const uint8_t params[2] = {reg_addr, len};
    _sendPacket(id, INST_READ, params, 2);
    return _readResponse(id, out_buf, len, nullptr, timeout_us);
}

bool FeetechBus::writeReg(uint8_t id, uint8_t reg_addr, const uint8_t* data, uint8_t len) {
    if (len > 32) return false;
    uint8_t params[33];
    params[0] = reg_addr;
    for (uint8_t i = 0; i < len; ++i) {
        params[1 + i] = data[i];
    }
    _sendPacket(id, INST_WRITE, params, static_cast<uint8_t>(len + 1));
    if (id == BROADCAST_ID) {
        return true;
    }
    return _readResponse(id, nullptr, 0, nullptr, 2500);
}

bool FeetechBus::readModel(uint8_t id, uint16_t& out_model) {
    uint8_t raw[2] = {0};
    if (!readReg(id, REG_MODEL_L, raw, 2)) {
        return false;
    }
    // Model number is stored little-endian in Feetech EEPROM
    out_model = static_cast<uint16_t>(raw[0]) | (static_cast<uint16_t>(raw[1]) << 8);
    return true;
}

bool FeetechBus::setTorque(uint8_t id, bool enable) {
    const uint8_t val = enable ? 1 : 0;
    return writeReg(id, REG_TORQUE_EN, &val, 1);
}

bool FeetechBus::setTorqueAll(const uint8_t* ids, uint8_t count, bool enable) {
    bool ok = true;
    for (uint8_t i = 0; i < count; ++i) {
        ok = setTorque(ids[i], enable) && ok;
    }
    return ok;
}

bool FeetechBus::readTelemetry(uint8_t id, ServoTelemetry& out) {
    uint8_t raw[8] = {0};
    uint8_t err = 0;
    const uint8_t params[2] = {REG_PRESENT_POS, 8};
    _sendPacket(id, INST_READ, params, 2);

    if (!_readResponse(id, raw, 8, &err, 3500)) {
        out.valid = false;
        return false;
    }

    out.valid       = true;
    out.position    = _decode16(&raw[0]);
    const uint16_t spd = _decode16(&raw[2]);
    const uint16_t ld  = _decode16(&raw[4]);
    // Feetech encodes direction in bit 15 (speed) and bit 10 (load)
    out.speed       = (spd & 0x8000) ? -static_cast<int16_t>(spd & 0x7FFF) : static_cast<int16_t>(spd);
    out.load        = (ld  & 0x0400) ? -static_cast<int16_t>(ld  & 0x03FF) : static_cast<int16_t>(ld);
    out.voltage_dv  = raw[6];
    out.temp_c      = raw[7];
    out.error_flags = err;
    return true;
}

uint32_t FeetechBus::syncWritePositions(const uint8_t* ids,
                                        const uint16_t* positions,
                                        uint8_t count,
                                        uint16_t move_time_ms,
                                        uint16_t move_speed) {
    if (count == 0 || count > 12) return 0;

    static constexpr uint8_t DATA_LEN_PER_SERVO = 6;  // pos(2) + time(2) + speed(2)
    uint8_t params[2 + 12 * (1 + DATA_LEN_PER_SERVO)];
    params[0] = REG_GOAL_POS;
    params[1] = DATA_LEN_PER_SERVO;

    uint8_t idx = 2;
    for (uint8_t i = 0; i < count; ++i) {
        params[idx++] = ids[i];
        _encode16(positions[i], &params[idx]); idx += 2;
        _encode16(move_time_ms, &params[idx]); idx += 2;
        _encode16(move_speed,   &params[idx]); idx += 2;
    }

    const uint32_t t0 = micros();
    _sendPacket(BROADCAST_ID, INST_SYNC_WRITE, params, idx);
    return micros() - t0;
}

uint32_t FeetechBus::syncWritePositionsWithSpeeds(const uint8_t* ids,
                                                  const uint16_t* positions,
                                                  const uint16_t* speeds,
                                                  uint8_t count) {
    if (count == 0 || count > 12) return 0;

    static constexpr uint8_t DATA_LEN_PER_SERVO = 6;  // pos(2) + time(2) + speed(2)
    uint8_t params[2 + 12 * (1 + DATA_LEN_PER_SERVO)];
    params[0] = REG_GOAL_POS;
    params[1] = DATA_LEN_PER_SERVO;

    uint8_t idx = 2;
    for (uint8_t i = 0; i < count; ++i) {
        params[idx++] = ids[i];
        _encode16(positions[i], &params[idx]); idx += 2;
        _encode16(0,            &params[idx]); idx += 2;
        _encode16(speeds[i],    &params[idx]); idx += 2;
    }

    const uint32_t t0 = micros();
    _sendPacket(BROADCAST_ID, INST_SYNC_WRITE, params, idx);
    return micros() - t0;
}

} // namespace intellar
