/**
 * @file main_rt.cpp
 * @brief Step 2: Intellar Robotics 100 Hz Real-Time Arm Firmware (M5Stack Atom).
 *
 * Features:
 *   - Deterministic 100 Hz SYNC_WRITE loop on Feetech STS bus (TX=21, RX=25 @ 1 Mbps)
 *   - Soft limits enforced on all 6 axes before every bus frame
 *   - Binary USB protocol (common/protocol/intellar_protocol.h) with CRC-16/CCITT
 *   - Round-robin non-blocking servo telemetry (positions, loads, temps, voltage)
 *   - Instant ESTOP & torque control
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "board_mecharm270_atom.h"
#include "feetech_bus.h"
#include "intellar_protocol.h"

using namespace intellar;
using namespace intellar::protocol;

static FeetechBus g_bus(Serial2);

// Joint direction multipliers from board_mecharm270_atom.h
static constexpr float TICKS_PER_DEG = 4096.0f / 360.0f;
static constexpr float DEG_PER_TICK  = 360.0f / 4096.0f;

// Real-time arm state
static float    g_cmd_deg[NUM_JOINTS]    = {0};  // Latest target from USB / ESP-NOW
static float    g_smooth_deg[NUM_JOINTS] = {0};  // 100 Hz rate-limited setpoint sent to servos
static float    g_vel_dps[NUM_JOINTS]    = {0};  // Current joint velocity (deg/s) for smooth ramp
static float    g_meas_deg[NUM_JOINTS]   = {0};
static int16_t  g_load[NUM_JOINTS]       = {0};
static uint8_t  g_temp[NUM_JOINTS]       = {0};
static uint16_t g_voltage_mv             = 7400;
static bool     g_torque_en              = false;
static bool     g_estop                  = false;
static bool     g_stream_mode            = false; // true when profile==2 (50-100Hz streaming)
static uint16_t g_last_loop_us           = 0;
static uint16_t g_tx_seq                 = 0;

// ESP-NOW wireless peer state & lock-free 8-slot RX ring buffer (prevents burst drops)
struct EspNowSlot {
    uint8_t mac[6];
    uint8_t buf[96];
    uint8_t len;
};
static constexpr uint8_t RX_RING_SIZE    = 8;
static EspNowSlot        g_rx_ring[RX_RING_SIZE];
static volatile uint8_t  g_rx_head       = 0;
static volatile uint8_t  g_rx_tail       = 0;
static uint8_t           g_peer_mac[6]   = {0};
static bool              g_has_peer      = false;
static bool              g_last_rx_espnow = false;
static uint32_t          g_last_stream_rx_ms = 0;
static uint32_t          g_quintic_end_ms    = 0;
static bool              g_telem_immediate   = false;

// Onboard 100 Hz minimum-jerk quintic spline state (profile == 1 & CMD_HOME)
static bool              g_quintic_active            = false;
static uint32_t          g_quintic_t0_us             = 0;
static uint32_t          g_quintic_dur_us            = 1000000;
static float             g_quintic_start[NUM_JOINTS] = {0};
static float             g_quintic_goal[NUM_JOINTS]  = {0};
static int16_t           g_last_p2p_cdeg[NUM_JOINTS] = {32767, 32767, 32767, 32767, 32767, 32767};

// Safety motion limits (protects MechArm 270 gears & eliminates packet-gap resonance!)
static constexpr float MAX_VEL_P2P_DPS      = 65.0f;   // Point-to-point max speed (HOME / SEQ)
static constexpr float MAX_ACC_P2P_DPS2     = 150.0f;  // Point-to-point gentle ramp
static constexpr float MAX_VEL_STREAM_DPS   = 150.0f;  // Streaming safety velocity cap
static constexpr float MAX_ACC_STREAM_DPS2  = 280.0f;  // Streaming acceleration cap
static constexpr float STREAM_ENGAGE_DEG    = 18.0f;   // Fall back to gentle ramp if jump > 18 deg
static constexpr float DT_LOOP              = 0.01f;   // 100 Hz loop period (10 ms)

// Incoming stream velocity estimator (50 Hz -> 100 Hz zero-lag reconstruction)
static float           g_prev_cmd_deg[NUM_JOINTS] = {0};
static float           g_cmd_vel_dps[NUM_JOINTS]  = {0};
static uint32_t        g_last_stream_rx_us        = 0;
static float           g_last_qservo[NUM_JOINTS]  = {0};

// Runtime-tunable control & feedforward parameters (validated A/B defaults; adjustable live over COM10 @CFG)
static float           g_cfg_vel_ff      = 1.0f;   // Stream velocity reconstruction feedforward (0..1.2)
static float           g_cfg_kp          = 16.0f;  // Stream position error gain (s^-1)
static float           g_cfg_servo_kv    = 0.030f; // Servo proportional lag feedforward (s)
static float           g_cfg_stiction    = 0.0f;   // Smooth tanh stiction preload (deg)
static bool            g_cfg_use_gspd    = true;   // Engage STS3215 closed-loop speed PI (spd_I=200, ACC=0)
static float           g_cfg_gspd_mult   = 1.15f;  // Dynamic gspd multiplier over |vel|
static float           g_cfg_gspd_min    = 120.0f; // Minimum gspd floor (ticks/s)
static uint8_t         g_cfg_acc_reg     = 0;      // Feetech REG_ACCEL (RAM)
static bool            g_scope_en        = false;  // 50 Hz CSV scope output on COM10

static inline uint16_t degToTicks(uint8_t idx, float deg) {
    deg = constrain(deg, board::JOINT_MIN_DEG[idx], board::JOINT_MAX_DEG[idx]);
    float t = static_cast<float>(board::SERVO_CENTER_TICK) + board::JOINT_DIR[idx] * deg * TICKS_PER_DEG;
    return static_cast<uint16_t>(constrain(t, 0.0f, 4095.0f) + 0.5f);
}

static inline float ticksToDeg(uint8_t idx, uint16_t ticks) {
    return board::JOINT_DIR[idx] * (static_cast<float>(ticks) - static_cast<float>(board::SERVO_CENTER_TICK)) * DEG_PER_TICK;
}

static void sendPacket(MsgType type, const uint8_t* payload, uint8_t payload_len, bool also_espnow = false) {
    uint8_t frame[96];
    if (sizeof(PacketHeader) + payload_len + 2 > sizeof(frame)) return;

    PacketHeader hdr;
    hdr.magic[0]    = MAGIC_0;
    hdr.magic[1]    = MAGIC_1;
    hdr.version     = PROTOCOL_VERSION;
    hdr.type        = static_cast<uint8_t>(type);
    hdr.seq         = ++g_tx_seq;
    hdr.payload_len = payload_len;

    memcpy(frame, &hdr, sizeof(hdr));
    if (payload_len > 0 && payload != nullptr) {
        memcpy(frame + sizeof(hdr), payload, payload_len);
    }
    const size_t body_len = sizeof(hdr) + payload_len;
    const uint16_t crc = crc16_ccitt(frame, body_len);
    frame[body_len]     = static_cast<uint8_t>(crc & 0xFF);
    frame[body_len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFF);

    if (!g_scope_en) {
        Serial.write(frame, body_len + 2);
    }
    if (also_espnow && g_has_peer) {
        esp_now_send(g_peer_mac, frame, body_len + 2);
    }
}

static void sendTelemetry(bool also_espnow = false) {
    TelemetryPayload t{};
    t.state          = static_cast<uint8_t>(g_estop ? ArmState::ESTOP_ACTIVE : (g_torque_en ? ArmState::MOVING : ArmState::IDLE));
    t.torque_mask    = g_torque_en ? 0x3F : 0x00;
    t.bus_voltage_mv = g_voltage_mv;
    t.loop_time_us   = g_last_loop_us;

    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        t.angles_cdeg[i]   = static_cast<int16_t>(roundf(g_meas_deg[i] * 100.0f));
        t.load_permille[i] = g_load[i];
        t.temp_c[i]        = g_temp[i];
    }
    sendPacket(MsgType::TELEMETRY, reinterpret_cast<const uint8_t*>(&t), sizeof(t), also_espnow);
}

static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    if (len <= 0 || len > 96) return;
    const uint8_t head = g_rx_head;
    const uint8_t next = (head + 1) % RX_RING_SIZE;
    if (next == g_rx_tail) return;  // Ring full
    memcpy(g_rx_ring[head].mac, mac, 6);
    memcpy(g_rx_ring[head].buf, data, static_cast<size_t>(len));
    g_rx_ring[head].len = static_cast<uint8_t>(len);
    g_rx_head = next;
}

static void ensureEspNowPeer(const uint8_t* mac) {
    if (g_has_peer && memcmp(g_peer_mac, mac, 6) == 0) return;
    if (g_has_peer) {
        esp_now_del_peer(g_peer_mac);
    }
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 1;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) {
        memcpy(g_peer_mac, mac, 6);
        g_has_peer = true;
    }
}

static void startQuinticMove(const float goal[NUM_JOINTS], uint16_t req_dur_ms) {
    float max_delta = 0.0f;
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        g_quintic_start[i] = g_smooth_deg[i];
        g_quintic_goal[i]  = constrain(goal[i], board::JOINT_MIN_DEG[i], board::JOINT_MAX_DEG[i]);
        g_cmd_deg[i]       = g_quintic_goal[i];
        const float d = fabsf(g_quintic_goal[i] - g_quintic_start[i]);
        if (d > max_delta) max_delta = d;
    }
    if (max_delta < 0.03f) {
        g_quintic_active = false;
        for (uint8_t i = 0; i < NUM_JOINTS; ++i) g_vel_dps[i] = 0.0f;
        return;
    }
    // Enforce safe peak velocity (1.875*d/T <= 65 dps) & peak accel (5.7735*d/T^2 <= 150 dps2)
    const float min_v_dur = 1.875f * max_delta / MAX_VEL_P2P_DPS;
    const float min_a_dur = sqrtf(5.7735f * max_delta / MAX_ACC_P2P_DPS2);
    float dur_s = static_cast<float>(req_dur_ms) * 0.001f;
    if (dur_s < min_v_dur) dur_s = min_v_dur;
    if (dur_s < min_a_dur) dur_s = min_a_dur;
    if (dur_s < 0.30f)     dur_s = 0.30f;

    g_quintic_t0_us  = micros();
    g_quintic_dur_us = static_cast<uint32_t>(dur_s * 1000000.0f);
    g_quintic_active = true;
    g_stream_mode    = false;
}

static void handlePacket(const PacketHeader& hdr, const uint8_t* payload, bool from_espnow = false) {
    g_last_rx_espnow = from_espnow;
    const MsgType type = static_cast<MsgType>(hdr.type);
    switch (type) {
        case MsgType::PING:
            g_telem_immediate = true;
            break;

        case MsgType::ESTOP:
            g_estop = true;
            g_torque_en = false;
            g_quintic_active = false;
            g_bus.setTorqueAll(board::JOINT_IDS, NUM_JOINTS, false);
            g_telem_immediate = true;
            break;

        case MsgType::TORQUE_ENABLE:
            if (hdr.payload_len >= sizeof(CmdTorquePayload)) {
                const auto* p = reinterpret_cast<const CmdTorquePayload*>(payload);
                g_estop = false;
                g_quintic_active = false;
                g_torque_en = (p->enable != 0);
                if (g_torque_en) {
                    // Sync target & smoother to current measured pose before enabling torque (zero jump)
                    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                        g_cmd_deg[i]    = g_meas_deg[i];
                        g_smooth_deg[i] = g_meas_deg[i];
                        g_vel_dps[i]    = 0.0f;
                    }
                }
                g_bus.setTorqueAll(board::JOINT_IDS, NUM_JOINTS, g_torque_en);
                g_telem_immediate = true;
            }
            break;

        case MsgType::CMD_JOINTS:
            if (hdr.payload_len >= sizeof(CmdJointsPayload) && !g_estop) {
                const auto* p = reinterpret_cast<const CmdJointsPayload*>(payload);
                if (!g_torque_en) {
                    g_torque_en = true;
                    g_bus.setTorqueAll(board::JOINT_IDS, NUM_JOINTS, true);
                }
                if (p->profile == 1 || p->profile == 0) {
                    // Native onboard 100 Hz minimum-jerk quintic spline (immune to USB/Wi-Fi jitter!)
                    if (!(g_quintic_active && memcmp(g_last_p2p_cdeg, p->angles_cdeg, sizeof(g_last_p2p_cdeg)) == 0)) {
                        memcpy(g_last_p2p_cdeg, p->angles_cdeg, sizeof(g_last_p2p_cdeg));
                        float goal[NUM_JOINTS];
                        for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                            goal[i] = static_cast<float>(p->angles_cdeg[i]) * 0.01f;
                        }
                        startQuinticMove(goal, p->duration_ms);
                    }
                    g_telem_immediate = true;
                } else {
                    // profile == 2: smooth 100 Hz velocity-reconstructed streaming
                    const uint32_t rx_us = micros();
                    const float dt_rx = (g_last_stream_rx_us > 0) ? ((rx_us - g_last_stream_rx_us) * 1e-6f) : 0.0f;
                    g_quintic_active = false;
                    g_stream_mode = true;
                    g_last_stream_rx_ms = millis();
                    g_last_stream_rx_us = rx_us;
                    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                        const float deg = constrain(static_cast<float>(p->angles_cdeg[i]) * 0.01f,
                                                    board::JOINT_MIN_DEG[i], board::JOINT_MAX_DEG[i]);
                        if (dt_rx >= 0.008f && dt_rx <= 0.120f) {
                            const float raw_v = constrain((deg - g_prev_cmd_deg[i]) / dt_rx,
                                                          -MAX_VEL_STREAM_DPS, MAX_VEL_STREAM_DPS);
                            g_cmd_vel_dps[i] = 0.50f * g_cmd_vel_dps[i] + 0.50f * raw_v;
                        } else {
                            g_cmd_vel_dps[i] = 0.0f;
                        }
                        g_prev_cmd_deg[i] = deg;
                        g_cmd_deg[i] = deg;
                    }
                }
            }
            break;

        case MsgType::CMD_HOME:
            if (!g_estop) {
                g_torque_en = true;
                g_bus.setTorqueAll(board::JOINT_IDS, NUM_JOINTS, true);
                for (uint8_t i = 0; i < NUM_JOINTS; ++i) g_last_p2p_cdeg[i] = 32766;
                const float home_zero[NUM_JOINTS] = {0};
                startQuinticMove(home_zero, 1400);
                g_telem_immediate = true;
            }
            break;

        default:
            break;
    }
}

static void pollEspNowRx() {
    while (g_rx_tail != g_rx_head) {
        const uint8_t tail = g_rx_tail;
        const size_t len = g_rx_ring[tail].len;
        const uint8_t* buf = g_rx_ring[tail].buf;
        if (len >= sizeof(PacketHeader) + 2 && buf[0] == MAGIC_0 && buf[1] == MAGIC_1) {
            const auto* hdr = reinterpret_cast<const PacketHeader*>(buf);
            const size_t expected = sizeof(PacketHeader) + hdr->payload_len + 2;
            if (hdr->version == PROTOCOL_VERSION && len >= expected) {
                const size_t body_len = expected - 2;
                const uint16_t rx_crc = static_cast<uint16_t>(buf[body_len]) |
                                        (static_cast<uint16_t>(buf[body_len + 1]) << 8);
                if (rx_crc == crc16_ccitt(buf, body_len)) {
                    ensureEspNowPeer(g_rx_ring[tail].mac);
                    handlePacket(*hdr, buf + sizeof(PacketHeader), true);
                }
            }
        }
        g_rx_tail = (tail + 1) % RX_RING_SIZE;
    }
}

static void dumpServoRegisters() {
    Serial.println("BEGIN_SERVO_DUMP");
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        const uint8_t id = board::JOINT_IDS[i];
        uint8_t eeprom1[20] = {0};  // 0x03..0x16
        uint8_t eeprom2[17] = {0};  // 0x17..0x27
        uint8_t ram[24]     = {0};  // 0x28..0x3F
        const bool ok1 = g_bus.readReg(id, 0x03, eeprom1, sizeof(eeprom1), 8000);
        const bool ok2 = g_bus.readReg(id, 0x17, eeprom2, sizeof(eeprom2), 8000);
        const bool ok3 = g_bus.readReg(id, 0x28, ram,     sizeof(ram),     8000);
        Serial.printf("SERVO id=%u ok=%u,%u,%u", id, ok1, ok2, ok3);
        if (ok1 && ok2 && ok3) {
            auto u16 = [](const uint8_t* p) -> uint16_t {
                return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
            };
            const uint16_t model      = u16(&eeprom1[0x03 - 0x03]);
            const uint8_t  ret_delay  = eeprom1[0x07 - 0x03];
            const uint16_t max_torque = u16(&eeprom1[0x10 - 0x03]);
            const uint8_t  phase      = eeprom1[0x12 - 0x03];
            const uint8_t  p_gain     = eeprom1[0x15 - 0x03];
            const uint8_t  d_gain     = eeprom1[0x16 - 0x03];
            const uint8_t  i_gain     = eeprom2[0x17 - 0x17];
            const uint16_t min_punch  = u16(&eeprom2[0x18 - 0x17]);
            const uint8_t  cw_dead    = eeprom2[0x1A - 0x17];
            const uint8_t  ccw_dead   = eeprom2[0x1B - 0x17];
            const uint16_t prot_cur   = u16(&eeprom2[0x1C - 0x17]);
            const uint8_t  ang_res    = eeprom2[0x1E - 0x17];
            const int16_t  ofs        = static_cast<int16_t>(u16(&eeprom2[0x1F - 0x17]));
            const uint8_t  mode       = eeprom2[0x21 - 0x17];
            const uint8_t  prot_trq   = eeprom2[0x22 - 0x17];
            const uint8_t  ovl_trq    = eeprom2[0x24 - 0x17];
            const uint8_t  spd_p      = eeprom2[0x25 - 0x17];
            const uint8_t  spd_i      = eeprom2[0x27 - 0x17];

            const uint8_t  trq_en     = ram[0x28 - 0x28];
            const uint8_t  accel      = ram[0x29 - 0x28];
            const uint16_t goal_pos   = u16(&ram[0x2A - 0x28]);
            const uint16_t goal_spd   = u16(&ram[0x2E - 0x28]);
            const uint16_t trq_lim    = u16(&ram[0x30 - 0x28]);
            const uint8_t  lock       = ram[0x37 - 0x28];
            const uint16_t pres_pos   = u16(&ram[0x38 - 0x28]);
            const uint16_t pres_spd   = u16(&ram[0x3A - 0x28]);
            const uint16_t pres_load  = u16(&ram[0x3C - 0x28]);
            const uint8_t  pres_volt  = ram[0x3E - 0x28];
            const uint8_t  pres_temp  = ram[0x3F - 0x28];

            Serial.printf(" model=%u ret_dly=%u max_trq=%u phase=0x%02X P=%u D=%u I=%u punch=%u dead_cw=%u dead_ccw=%u prot_cur=%u res=%u ofs=%d mode=%u prot_trq=%u ovl_trq=%u spd_P=%u spd_I=%u | en=%u acc=%u gpos=%u gspd=%u trq_lim=%u lock=%u pos=%u spd=%u load=%u volt_dv=%u temp=%u",
                          model, ret_delay, max_torque, phase,
                          p_gain, d_gain, i_gain, min_punch, cw_dead, ccw_dead,
                          prot_cur, ang_res, ofs, mode, prot_trq, ovl_trq, spd_p, spd_i,
                          trq_en, accel, goal_pos, goal_spd, trq_lim, lock,
                          pres_pos, pres_spd, pres_load, pres_volt, pres_temp);
        }
        Serial.println();
    }
    Serial.println("END_SERVO_DUMP");
}

static void writeJ1Pid(uint8_t p_val, uint8_t d_val, uint8_t i_val, uint16_t punch_val) {
    const uint8_t unlock = 0;
    const uint8_t lock   = 1;
    const uint8_t punch_le[2] = {
        static_cast<uint8_t>(punch_val & 0xFF),
        static_cast<uint8_t>((punch_val >> 8) & 0xFF)
    };
    g_bus.writeReg(1, 0x37, &unlock, 1);
    delay(4);
    g_bus.writeReg(1, 0x15, &p_val, 1);
    g_bus.writeReg(1, 0x16, &d_val, 1);
    g_bus.writeReg(1, 0x17, &i_val, 1);
    g_bus.writeReg(1, 0x18, punch_le, 2);
    delay(4);
    g_bus.writeReg(1, 0x37, &lock, 1);
    Serial.printf("OK_J1PID P=%u D=%u I=%u punch=%u\n", p_val, d_val, i_val, punch_val);
}

static void handleAsciiCmd(const char* line) {
    if (strncmp(line, "@DUMP", 5) == 0) {
        dumpServoRegisters();
    } else if (strncmp(line, "@SCOPE ", 7) == 0) {
        g_scope_en = (atoi(line + 7) != 0);
        Serial.printf("OK_SCOPE %d\n", g_scope_en ? 1 : 0);
    } else if (strncmp(line, "@CFG ", 5) == 0) {
        int use_gspd = 0, acc_r = 0;
        float vff = g_cfg_vel_ff, kp = g_cfg_kp, skv = g_cfg_servo_kv, stic = g_cfg_stiction;
        float gmult = g_cfg_gspd_mult, gmin = g_cfg_gspd_min;
        const int n = sscanf(line + 5, "%f %f %f %f %d %f %f %d",
                             &vff, &kp, &skv, &stic, &use_gspd, &gmult, &gmin, &acc_r);
        if (n >= 5) {
            g_cfg_vel_ff    = constrain(vff, 0.0f, 1.3f);
            g_cfg_kp        = constrain(kp, 2.0f, 40.0f);
            g_cfg_servo_kv  = constrain(skv, -0.05f, 0.15f);
            g_cfg_stiction  = constrain(stic, 0.0f, 1.5f);
            g_cfg_use_gspd  = (use_gspd != 0);
            if (n >= 6) g_cfg_gspd_mult = constrain(gmult, 0.5f, 4.0f);
            if (n >= 7) g_cfg_gspd_min  = constrain(gmin, 40.0f, 1500.0f);
            if (n >= 8) {
                g_cfg_acc_reg = static_cast<uint8_t>(constrain(acc_r, 0, 150));
                for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                    g_bus.writeReg(board::JOINT_IDS[i], FeetechBus::REG_ACCEL, &g_cfg_acc_reg, 1);
                }
            }
            Serial.printf("OK_CFG vff=%.2f kp=%.1f skv=%.3f stic=%.2f gspd=%d mult=%.2f min=%.0f acc=%u\n",
                          g_cfg_vel_ff, g_cfg_kp, g_cfg_servo_kv, g_cfg_stiction,
                          g_cfg_use_gspd ? 1 : 0, g_cfg_gspd_mult, g_cfg_gspd_min, g_cfg_acc_reg);
        }
    } else if (strncmp(line, "@J1PID ", 7) == 0) {
        int p = 32, d = 32, i = 0, punch = 16;
        if (sscanf(line + 7, "%d %d %d %d", &p, &d, &i, &punch) == 4) {
            writeJ1Pid(static_cast<uint8_t>(constrain(p, 4, 80)),
                       static_cast<uint8_t>(constrain(d, 0, 80)),
                       static_cast<uint8_t>(constrain(i, 0, 20)),
                       static_cast<uint16_t>(constrain(punch, 0, 80)));
        }
    } else if (strncmp(line, "@J1RESTORE", 10) == 0) {
        writeJ1Pid(32, 32, 0, 16);
    }
}

// Streaming binary packet parser + @ASCII diagnostic console on USB Serial (COM10)
static void pollUsbRx() {
    static uint8_t  rx_buf[96];
    static size_t   rx_idx = 0;
    static size_t   expected_total = 0;
    static char     ascii_buf[96];
    static size_t   ascii_idx = 0;
    static bool     in_ascii = false;

    while (Serial.available() > 0) {
        const uint8_t b = static_cast<uint8_t>(Serial.read());

        if (in_ascii) {
            if (b == '\n' || b == '\r') {
                ascii_buf[ascii_idx] = '\0';
                if (ascii_idx > 0) handleAsciiCmd(ascii_buf);
                ascii_idx = 0;
                in_ascii = false;
            } else if (ascii_idx + 1 < sizeof(ascii_buf)) {
                ascii_buf[ascii_idx++] = static_cast<char>(b);
            }
            continue;
        }

        if (rx_idx == 0) {
            if (b == MAGIC_0) {
                rx_buf[rx_idx++] = b;
            } else if (b == 'D') {
                dumpServoRegisters();
            } else if (b == '@') {
                in_ascii = true;
                ascii_idx = 0;
                ascii_buf[ascii_idx++] = '@';
            }
            continue;
        }
        if (rx_idx == 1) {
            if (b == MAGIC_1) rx_buf[rx_idx++] = b;
            else rx_idx = (b == MAGIC_0) ? 1 : 0;
            continue;
        }

        rx_buf[rx_idx++] = b;

        if (rx_idx == sizeof(PacketHeader)) {
            const auto* hdr = reinterpret_cast<const PacketHeader*>(rx_buf);
            if (hdr->version != PROTOCOL_VERSION || hdr->payload_len > 64) {
                rx_idx = 0;
                continue;
            }
            expected_total = sizeof(PacketHeader) + hdr->payload_len + 2;
        }

        if (expected_total > 0 && rx_idx >= expected_total) {
            const size_t body_len = expected_total - 2;
            const uint16_t rx_crc = static_cast<uint16_t>(rx_buf[body_len]) |
                                    (static_cast<uint16_t>(rx_buf[body_len + 1]) << 8);
            if (rx_crc == crc16_ccitt(rx_buf, body_len)) {
                const auto* hdr = reinterpret_cast<const PacketHeader*>(rx_buf);
                handlePacket(*hdr, rx_buf + sizeof(PacketHeader));
            }
            rx_idx = 0;
            expected_total = 0;
        }
    }
}

void setup() {
    Serial.setRxBufferSize(512);
    Serial.begin(115200);

    // Initialize ESP-NOW on fixed channel 1 (~1-2 ms wireless link to Intellar Engine)
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(onEspNowRecv);
    }

    g_bus.setSeries(ServoSeries::STS_LE);
    g_bus.begin(board::SERVO_UART_BAUD, board::SERVO_UART_RX, board::SERVO_UART_TX);
    delay(50);

    // Disable servo internal trapezoidal planner (ACC=0) so the servo's 1 kHz PID
    // tracks our 100 Hz Atom trajectory directly without braking-zone resonance!
    const uint8_t direct_acc = 0;
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        g_bus.writeReg(board::JOINT_IDS[i], FeetechBus::REG_ACCEL, &direct_acc, 1);
        ServoTelemetry t;
        if (g_bus.readTelemetry(board::JOINT_IDS[i], t)) {
            g_meas_deg[i]   = ticksToDeg(i, t.position);
            g_cmd_deg[i]    = g_meas_deg[i];
            g_smooth_deg[i] = g_meas_deg[i];
            g_load[i]       = t.load;
            g_temp[i]       = t.temp_c;
            if (t.voltage_dv > 0) g_voltage_mv = static_cast<uint16_t>(t.voltage_dv) * 100;
        }
    }
}

void loop() {
    static constexpr uint32_t PERIOD_US = 10000;  // 100 Hz deterministic loop
    static uint32_t next_tick = micros();
    static uint8_t  poll_joint = 0;

    pollUsbRx();
    pollEspNowRx();

    const uint32_t now = micros();
    if (static_cast<int32_t>(now - next_tick) >= 0) {
        const uint32_t t0 = now;
        next_tick += PERIOD_US;
        if (static_cast<int32_t>(now - next_tick) > 20000) {
            next_tick = now + PERIOD_US;
        }

        // 1. 100 Hz deterministic motion engine:
        //    - Mode A: Native onboard minimum-jerk quintic spline (profile==1 / HOME / SEQ)
        //    - Mode B: Acceleration-limited overshoot-free streaming tracker (profile==2)
        if (g_torque_en && !g_estop) {
            uint16_t ticks[NUM_JOINTS];
            uint16_t speeds[NUM_JOINTS];
            if (g_quintic_active) {
                float u = static_cast<float>(now - g_quintic_t0_us) / static_cast<float>(g_quintic_dur_us);
                if (u >= 1.0f) {
                    g_quintic_active = false;
                    g_quintic_end_ms = millis();
                    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                        g_smooth_deg[i]  = g_quintic_goal[i];
                        g_prev_cmd_deg[i]= g_quintic_goal[i];
                        g_cmd_vel_dps[i] = 0.0f;
                        g_vel_dps[i]     = 0.0f;
                        g_last_qservo[i] = g_smooth_deg[i];
                        ticks[i]         = degToTicks(i, g_smooth_deg[i]);
                        speeds[i]        = 0;
                    }
                } else {
                    if (u < 0.0f) u = 0.0f;
                    const float s = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
                    const float one_m_u = 1.0f - u;
                    const float ds_dt = (30.0f * u * u * one_m_u * one_m_u) / (static_cast<float>(g_quintic_dur_us) * 1e-6f);
                    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                        const float delta = g_quintic_goal[i] - g_quintic_start[i];
                        g_smooth_deg[i]  = g_quintic_start[i] + s * delta;
                        g_vel_dps[i]     = ds_dt * delta;
                        g_last_qservo[i] = g_smooth_deg[i];
                        ticks[i]         = degToTicks(i, g_smooth_deg[i]);
                        speeds[i]        = 0;
                    }
                }
                g_bus.syncWritePositions(board::JOINT_IDS, ticks, NUM_JOINTS, 0, 0);
            } else {
                const bool stream_fresh = (millis() - g_last_stream_rx_ms) <= 55;
                const float dt_since_rx = stream_fresh
                    ? constrain((now - g_last_stream_rx_us) * 1e-6f, 0.0f, 0.030f)
                    : 0.0f;
                if (!stream_fresh) {
                    for (uint8_t i = 0; i < NUM_JOINTS; ++i) g_cmd_vel_dps[i] = 0.0f;
                }

                for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
                    const float err_raw = g_cmd_deg[i] - g_smooth_deg[i];
                    const float abs_err_raw = fabsf(err_raw);
                    const bool fast_stream = g_stream_mode && (abs_err_raw < STREAM_ENGAGE_DEG);
                    const float v_cap = fast_stream ? MAX_VEL_STREAM_DPS  : MAX_VEL_P2P_DPS;
                    const float a_cap = fast_stream ? MAX_ACC_STREAM_DPS2 : MAX_ACC_P2P_DPS2;

                    float signed_v = 0.0f;
                    if (fast_stream && stream_fresh && g_cfg_vel_ff > 0.01f) {
                        // Zero-lag 50->100 Hz linear interpolation + proportional tracking
                        const float pred_cmd = constrain(
                            g_cmd_deg[i] + g_cfg_vel_ff * g_cmd_vel_dps[i] * dt_since_rx,
                            board::JOINT_MIN_DEG[i], board::JOINT_MAX_DEG[i]);
                        const float err_p = pred_cmd - g_smooth_deg[i];
                        signed_v = constrain(g_cfg_vel_ff * g_cmd_vel_dps[i] + g_cfg_kp * err_p,
                                             -v_cap, v_cap);
                    } else {
                        // Braking-safe convergence when stream stops or on large jumps
                        const float v_lin   = g_cfg_kp * abs_err_raw;
                        const float v_brake = sqrtf(2.0f * a_cap * abs_err_raw);
                        float desired_v = (v_lin < v_brake) ? v_lin : v_brake;
                        if (desired_v > v_cap) desired_v = v_cap;
                        if (abs_err_raw < 0.02f) desired_v = 0.0f;
                        signed_v = (err_raw >= 0.0f) ? desired_v : -desired_v;
                    }

                    const float max_dv = a_cap * DT_LOOP;
                    float dv = (signed_v - g_vel_dps[i]) * (fast_stream ? 0.65f : 1.0f);
                    if (dv >  max_dv) dv =  max_dv;
                    if (dv < -max_dv) dv = -max_dv;
                    g_vel_dps[i] += dv;

                    const float step = g_vel_dps[i] * DT_LOOP;
                    if (!stream_fresh && abs_err_raw < 0.02f && fabsf(g_vel_dps[i]) < 0.5f) {
                        g_smooth_deg[i] = g_cmd_deg[i];
                        g_vel_dps[i] = 0.0f;
                    } else {
                        g_smooth_deg[i] = constrain(g_smooth_deg[i] + step,
                                                    board::JOINT_MIN_DEG[i], board::JOINT_MAX_DEG[i]);
                    }

                    // Servo proportional-lag + smooth stiction feedforward
                    float q_servo = g_smooth_deg[i];
                    if (fast_stream) {
                        q_servo += g_cfg_servo_kv * g_vel_dps[i] +
                                   g_cfg_stiction * tanhf(g_vel_dps[i] / 2.5f);
                    }
                    g_last_qservo[i] = q_servo;
                    ticks[i] = degToTicks(i, q_servo);

                    const float spd_t = fabsf(g_vel_dps[i]) * TICKS_PER_DEG * g_cfg_gspd_mult;
                    speeds[i] = static_cast<uint16_t>(constrain(spd_t, g_cfg_gspd_min, 1800.0f));
                }

                if (g_cfg_use_gspd) {
                    g_bus.syncWritePositionsWithSpeeds(board::JOINT_IDS, ticks, speeds, NUM_JOINTS);
                } else {
                    g_bus.syncWritePositions(board::JOINT_IDS, ticks, NUM_JOINTS, 0, 0);
                }
            }
        }

        // 2. High-rate telemetry read: 3 servos per 10 ms tick -> full 6-axis refresh @ 50 Hz (~1.05 ms)!
        for (uint8_t k = 0; k < 3; ++k) {
            ServoTelemetry t;
            if (g_bus.readTelemetry(board::JOINT_IDS[poll_joint], t)) {
                g_meas_deg[poll_joint] = ticksToDeg(poll_joint, t.position);
                g_load[poll_joint]     = t.load;
                g_temp[poll_joint]     = t.temp_c;
                if (t.voltage_dv > 0) g_voltage_mv = static_cast<uint16_t>(t.voltage_dv) * 100;
            }
            poll_joint = (poll_joint + 1) % NUM_JOINTS;
        }

        // 3. Scheduled collision-free telemetry TX (50 Hz during streaming, 25 Hz during quintic P2P)
        static uint8_t telem_div = 0;
        ++telem_div;
        const uint32_t now_ms = millis();
        const bool streaming_active = (now_ms - g_last_stream_rx_ms) < 250;
        const bool p2p_active       = g_quintic_active || ((now_ms - g_quintic_end_ms) < 250);
        if (g_telem_immediate ||
            (streaming_active && (telem_div % 2 == 0)) ||
            (p2p_active && (telem_div % 4 == 0))) {
            g_telem_immediate = false;
            sendTelemetry(g_last_rx_espnow && g_has_peer);
        }

        if (g_scope_en && (telem_div % 2 == 0)) {
            Serial.printf("S,%lu,%.2f,%.2f,%.1f,%.2f,%.2f,%d,%d,%u\n",
                          static_cast<unsigned long>(now_ms),
                          g_cmd_deg[0], g_smooth_deg[0], g_vel_dps[0],
                          g_last_qservo[0], g_meas_deg[0],
                          static_cast<int>(g_load[0]), static_cast<int>(g_load[1]),
                          static_cast<unsigned>(g_voltage_mv));
        }

        g_last_loop_us = static_cast<uint16_t>(micros() - t0);
    }
}
