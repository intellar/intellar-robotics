/**
 * @file main.cpp
 * @brief Step 3: Intellar Robotics Wireless Teach Pendant (Intellar Engine + QMI8658 + ESP-NOW).
 *
 * Features:
 *   - Auto-detects QMI8658 (0x6A / 0x6B) on HAL I2C bus (SDA=18, SCL=8)
 *   - 100 Hz complementary IMU orientation filter (roll / pitch / yaw) with gyro bias calibration
 *   - Direct ESP-NOW link (~1-2 ms) to MechArm 270 M5Stack Atom (set ARM_MAC below)
 *   - Hold IMU via BOOT button (GPIO 0) or peri_touchpad Key 3 (GPIO 7)
 *   - Double-click BOOT (or peri_touchpad Key 0) -> smooth HOME
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "hal/board_config.h"
#include "intellar_protocol.h"
#include "pendant_ui.h"
#include "mecharm_ik.h"

using namespace intellar::protocol;
using namespace pendant;

// Target MechArm 270 M5Stack Atom MAC address (replace with your own Atom MAC)
static const uint8_t ARM_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};

// QMI8658 registers (verified on Intellar Engine peri_IMU & peri_imu_chain)
static constexpr uint8_t QMI_REG_WHO_AM_I = 0x00;
static constexpr uint8_t QMI_REG_CTRL1    = 0x02;
static constexpr uint8_t QMI_REG_CTRL2    = 0x03;
static constexpr uint8_t QMI_REG_CTRL3    = 0x04;
static constexpr uint8_t QMI_REG_CTRL7    = 0x08;
static constexpr uint8_t QMI_REG_AX_L     = 0x35;
static constexpr uint8_t QMI_REG_RESET    = 0x60;

static constexpr int PIN_BOOT_BTN = 0;

// IMU state
static uint8_t g_imu_addr = 0;
static bool    g_imu_ok   = false;
static float   g_gx_bias = 0.0f, g_gy_bias = 0.0f, g_gz_bias = 0.0f;
static float   g_roll = 0.0f, g_pitch = 0.0f, g_yaw = 0.0f;

// ESP-NOW & Arm telemetry state
static uint16_t g_tx_seq = 0;
static volatile bool g_telem_rx = false;
static TelemetryPayload g_arm_telem{};
static uint8_t  g_raw_telem_frame[96] = {0};
static size_t   g_raw_telem_len = 0;
static volatile bool g_usb_telem_pending = false;
static portMUX_TYPE g_telem_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t g_espnow_mtx = nullptr;
static float    g_arm_joints[NUM_JOINTS] = {0};
static bool     g_link_ok = false;
static volatile uint32_t g_last_tx_us = 0;
static volatile uint32_t g_last_rtt_us = 0;
static uint32_t g_last_telem_ms = 0;
static volatile uint32_t g_last_usb_cmd_ms = 0;  // Suppress background PING & ASCII logs while PC Studio streams

// Teleoperation anchor state
static bool  g_hold_active = false;
static float g_anchor_joints[NUM_JOINTS] = {0};
static float g_anchor_roll = 0.0f, g_anchor_pitch = 0.0f, g_anchor_yaw = 0.0f;

// Optional capacitive touchpad (peri_touchpad)
static bool g_touch_ok = false;
static int  g_touch_base[4] = {0};

// Touchscreen UI + Onboard Waypoint Sequencer (up to 12 poses)
static PendantUI g_ui;
static bool      g_estop = false;
static bool      g_torque_on = true;
static constexpr uint8_t MAX_WAYPOINTS = 12;
static float     g_waypoints[MAX_WAYPOINTS][NUM_JOINTS] = {0};
static uint8_t   g_wp_count = 0;
static bool      g_seq_playing = false;
static uint8_t   g_seq_idx = 0;
static uint32_t  g_seq_next_ms = 0;

// ------------------------------------------------------------------
// QMI8658 Minimal Driver
// ------------------------------------------------------------------
static bool qmiWrite(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool qmiReadBytes(uint8_t addr, uint8_t reg, uint8_t* out, size_t len) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<int>(addr), static_cast<int>(len)) != static_cast<int>(len)) return false;
    for (size_t i = 0; i < len; ++i) out[i] = Wire.read();
    return true;
}

static bool qmiReadRaw(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
    uint8_t buf[12];
    if (!qmiReadBytes(g_imu_addr, QMI_REG_AX_L, buf, 12)) return false;
    auto i16 = [&](int idx) -> int16_t {
        return static_cast<int16_t>(static_cast<uint16_t>(buf[idx]) | (static_cast<uint16_t>(buf[idx + 1]) << 8));
    };
    // G2 (16384 LSB/g), DPS512 (64 LSB/dps)
    ax = i16(0)  / 16384.0f;
    ay = i16(2)  / 16384.0f;
    az = i16(4)  / 16384.0f;
    gx = i16(6)  / 64.0f;
    gy = i16(8)  / 64.0f;
    gz = i16(10) / 64.0f;
    return true;
}

static bool initImu() {
    Wire.begin(hal::PIN_I2C_SDA, hal::PIN_I2C_SCL, 400000);
    delay(20);

    const uint8_t candidates[2] = {0x6A, 0x6B};
    for (uint8_t addr : candidates) {
        uint8_t who = 0;
        if (qmiReadBytes(addr, QMI_REG_WHO_AM_I, &who, 1) && who == 0x05) {
            g_imu_addr = addr;
            break;
        }
    }
    if (g_imu_addr == 0) {
        Serial.println("[IMU] ERROR: QMI8658 not found at 0x6A or 0x6B!");
        return false;
    }

    qmiWrite(g_imu_addr, QMI_REG_RESET, 0xB0);
    delay(80);
    qmiWrite(g_imu_addr, QMI_REG_CTRL1, 0x40);  // Auto-increment, LE
    qmiWrite(g_imu_addr, QMI_REG_CTRL2, 0x05);  // Accel +/-2g, 235 Hz
    qmiWrite(g_imu_addr, QMI_REG_CTRL3, 0x54);  // Gyro +/-512 dps (bits 6:4=5), 235 Hz
    qmiWrite(g_imu_addr, QMI_REG_CTRL7, 0x03);  // Enable accel + gyro
    delay(50);

    // Purge + gyro bias calibration (keep still ~0.3s at boot)
    float ax, ay, az, gx, gy, gz;
    for (int i = 0; i < 20; ++i) { qmiReadRaw(ax, ay, az, gx, gy, gz); delay(4); }

    float sx = 0, sy = 0, sz = 0;
    int valid = 0;
    for (int i = 0; i < 60; ++i) {
        if (qmiReadRaw(ax, ay, az, gx, gy, gz)) {
            sx += gx; sy += gy; sz += gz;
            ++valid;
        }
        delay(4);
    }
    if (valid > 0) {
        g_gx_bias = sx / valid;
        g_gy_bias = sy / valid;
        g_gz_bias = sz / valid;
    }
    // Initialize roll/pitch from gravity
    if (qmiReadRaw(ax, ay, az, gx, gy, gz)) {
        g_roll  = atan2f(ay, az) * 57.29578f;
        g_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    }
    Serial.printf("[IMU] QMI8658 ready @ 0x%02X | bias=(%.2f, %.2f, %.2f) dps\n",
                  g_imu_addr, g_gx_bias, g_gy_bias, g_gz_bias);
    return true;
}

static void updateImu(float dt) {
    if (!g_imu_ok) return;
    float ax, ay, az, gx, gy, gz;
    if (!qmiReadRaw(ax, ay, az, gx, gy, gz)) return;

    gx -= g_gx_bias;
    gy -= g_gy_bias;
    gz -= g_gz_bias;

    const float acc_roll  = atan2f(ay, az) * 57.29578f;
    const float acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

    // Complementary filter (96% gyro, 4% accel) for crisp low-latency teleop
    g_roll  = 0.96f * (g_roll  + gx * dt) + 0.04f * acc_roll;
    g_pitch = 0.96f * (g_pitch + gy * dt) + 0.04f * acc_pitch;
    if (fabsf(gz) > 0.6f) {
        g_yaw += gz * dt;  // Deadband suppresses yaw drift when still
    }
}

// ------------------------------------------------------------------
// ESP-NOW Binary Transport
// ------------------------------------------------------------------
static void espNowSendSafe(const uint8_t* data, size_t len) {
    if (g_espnow_mtx != nullptr && xSemaphoreTake(g_espnow_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
        g_last_tx_us = micros();
        esp_now_send(ARM_MAC, data, len);
        xSemaphoreGive(g_espnow_mtx);
    } else {
        g_last_tx_us = micros();
        esp_now_send(ARM_MAC, data, len);
    }
}

static void onEspNowRecv(const uint8_t* /*mac*/, const uint8_t* data, int len) {
    if (len < static_cast<int>(sizeof(PacketHeader) + 2)) return;
    if (data[0] != MAGIC_0 || data[1] != MAGIC_1) return;
    const auto* hdr = reinterpret_cast<const PacketHeader*>(data);
    const size_t expected = sizeof(PacketHeader) + hdr->payload_len + 2;
    if (hdr->version != PROTOCOL_VERSION || len < static_cast<int>(expected)) return;

    const size_t body_len = expected - 2;
    const uint16_t rx_crc = static_cast<uint16_t>(data[body_len]) |
                            (static_cast<uint16_t>(data[body_len + 1]) << 8);
    if (rx_crc != crc16_ccitt(data, body_len)) return;

    if (static_cast<MsgType>(hdr->type) == MsgType::TELEMETRY &&
        hdr->payload_len >= sizeof(TelemetryPayload)) {
        memcpy(&g_arm_telem, data + sizeof(PacketHeader), sizeof(TelemetryPayload));
        if (expected <= sizeof(g_raw_telem_frame)) {
            portENTER_CRITICAL(&g_telem_mux);
            memcpy(g_raw_telem_frame, data, expected);
            g_raw_telem_len = expected;
            g_usb_telem_pending = true;  // Forward immediately from Core 0 task!
            portEXIT_CRITICAL(&g_telem_mux);
        }
        g_last_rtt_us = micros() - g_last_tx_us;
        g_telem_rx = true;
    }
}

// Transparent USB -> ESP-NOW binary bridge (allows PC 3D Studio to drive arm wirelessly via Engine!)
static void pollUsbBridgeRx() {
    static uint8_t rx_buf[96];
    static size_t  rx_idx = 0;
    static size_t  expected_total = 0;

    while (Serial.available() > 0) {
        const uint8_t b = static_cast<uint8_t>(Serial.read());
        if (rx_idx == 0) {
            if (b == MAGIC_0) rx_buf[rx_idx++] = b;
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
                g_last_usb_cmd_ms = millis();
                espNowSendSafe(rx_buf, expected_total);
            }
            rx_idx = 0;
            expected_total = 0;
        }
    }
}

static void sendEspNowPacket(MsgType type, const uint8_t* payload, uint8_t payload_len) {
    uint8_t frame[96];
    if (sizeof(PacketHeader) + payload_len + 2 > sizeof(frame)) return;

    PacketHeader hdr{};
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

    espNowSendSafe(frame, body_len + 2);
}

static void initEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] Init FAILED!");
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, ARM_MAC, 6);
    peer.channel = 1;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) {
        Serial.printf("[ESP-NOW] Ready! Local MAC=%s -> Arm MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
                      WiFi.macAddress().c_str(),
                      ARM_MAC[0], ARM_MAC[1], ARM_MAC[2], ARM_MAC[3], ARM_MAC[4], ARM_MAC[5]);
    }
}

// ------------------------------------------------------------------
// Optional Capacitive Touchpad (peri_touchpad)
// ------------------------------------------------------------------
static void initTouchpad() {
    if (!hal::HAS_CAP_TOUCHPAD) return;
    const int pins[4] = {hal::PIN_TOUCH_HOME, hal::PIN_TOUCH_SAVE, hal::PIN_TOUCH_PLAY, hal::PIN_TOUCH_IMU};
    bool ok = true;
    for (int i = 0; i < 4; ++i) {
        long sum = 0;
        for (int k = 0; k < 12; ++k) { sum += touchRead(pins[i]); delay(2); }
        g_touch_base[i] = static_cast<int>(sum / 12);
        if (g_touch_base[i] <= 1000) ok = false;
    }
    g_touch_ok = ok;
    Serial.printf("[TOUCH] peri_touchpad %s (base=%d,%d,%d,%d)\n",
                  g_touch_ok ? "detected" : "not connected (using BOOT btn)",
                  g_touch_base[0], g_touch_base[1], g_touch_base[2], g_touch_base[3]);
}

static bool isTouchPressed(int idx) {
    if (!g_touch_ok) return false;
    const int pins[4] = {hal::PIN_TOUCH_HOME, hal::PIN_TOUCH_SAVE, hal::PIN_TOUCH_PLAY, hal::PIN_TOUCH_IMU};
    return touchRead(pins[idx]) > static_cast<uint32_t>(g_touch_base[idx] * 1.30f);
}

static void usbBridgeTask(void* /*arg*/) {
    uint8_t local_telem[96];
    for (;;) {
        pollUsbBridgeRx();
        size_t local_len = 0;
        if (g_usb_telem_pending) {
            portENTER_CRITICAL(&g_telem_mux);
            if (g_usb_telem_pending && g_raw_telem_len > 0 && g_raw_telem_len <= sizeof(local_telem)) {
                memcpy(local_telem, g_raw_telem_frame, g_raw_telem_len);
                local_len = g_raw_telem_len;
                g_usb_telem_pending = false;
            }
            portEXIT_CRITICAL(&g_telem_mux);
            if (local_len > 0) {
                Serial.write(local_telem, local_len);
            }
        }
        vTaskDelay(1);  // 1 ms non-blocking yield on Core 0 (never blocked by LVGL on Core 1!)
    }
}

// ------------------------------------------------------------------
// Main Loop (Core 1: 100 Hz IMU + LVGL 9 UI + Touchpad)
// ------------------------------------------------------------------
void setup() {
    Serial.setRxBufferSize(1024);
    Serial.begin(115200);
    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
    delay(400);

    Serial.println("\n===================================================");
    Serial.println(" Intellar Robotics — Wireless IMU Teach Pendant");
    Serial.printf(" Board: %s\n", hal::BOARD_NAME);
    Serial.println(" Hold BOOT (GPIO0) or Touch4 to grip & move arm!");
    Serial.println("===================================================");

    g_espnow_mtx = xSemaphoreCreateMutex();
    g_imu_ok = initImu();
    initTouchpad();
    initEspNow();
    g_ui.begin();
    xTaskCreatePinnedToCore(usbBridgeTask, "usb_bridge", 4096, nullptr, 3, nullptr, 0);
    sendEspNowPacket(MsgType::PING, nullptr, 0);
}

static void sendJointTargets(const float target[NUM_JOINTS], uint16_t duration_ms = 0, uint8_t profile = 2) {
    CmdJointsPayload cmd{};
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        cmd.angles_cdeg[i] = static_cast<int16_t>(roundf(target[i] * 100.0f));
    }
    cmd.duration_ms = duration_ms;
    cmd.profile     = profile;
    sendEspNowPacket(MsgType::CMD_JOINTS, reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd));
}

void loop() {
    static uint32_t last_imu_us = micros();
    static uint32_t last_tx_ms  = 0;
    static uint32_t last_ui_ms  = 0;
    static uint32_t last_log_ms = 0;
    static bool     prev_home   = false;
    static bool     prev_save   = false;
    static bool     prev_play   = false;

    // 1. Process incoming Arm telemetry for LVGL UI (USB forwarding runs on Core 0!)
    if (g_telem_rx) {
        g_telem_rx = false;
        g_link_ok = true;
        g_last_telem_ms = millis();
        for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
            g_arm_joints[i] = static_cast<float>(g_arm_telem.angles_cdeg[i]) * 0.01f;
        }
    }
    if (g_link_ok && (millis() - g_last_telem_ms) > 1500) {
        g_link_ok = false;
    }

    // 2. Update IMU at 100 Hz
    const uint32_t now_us = micros();
    if (now_us - last_imu_us >= 10000) {
        const float dt = (now_us - last_imu_us) * 1e-6f;
        last_imu_us = now_us;
        updateImu(dt);
    }

    // 3. Build UI snapshot & poll touchscreen
    uint8_t max_temp = 0;
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        if (g_arm_telem.temp_c[i] > max_temp) max_temp = g_arm_telem.temp_c[i];
    }
    UiState ui_st{};
    ui_st.link_ok     = g_link_ok;
    ui_st.rtt_ms      = g_last_rtt_us / 1000.0f;
    ui_st.estop       = g_estop;
    ui_st.torque_on   = g_torque_on;
    ui_st.hold_imu    = g_hold_active;
    ui_st.imu_ok      = g_imu_ok;
    ui_st.roll        = g_roll;
    ui_st.pitch       = g_pitch;
    ui_st.yaw         = g_yaw;
    ui_st.bus_volts   = g_arm_telem.bus_voltage_mv / 1000.0f;
    ui_st.max_temp_c  = max_temp;
    ui_st.wp_count    = g_wp_count;
    ui_st.seq_playing = g_seq_playing;
    ui_st.seq_idx     = g_seq_idx;
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) ui_st.joints[i] = g_arm_joints[i];
    mecharmFK(g_arm_joints, ui_st.tcp_x, ui_st.tcp_y, ui_st.tcp_z);

    static uint32_t last_touch_ms = 0;
    UiAction act{};
    if (millis() - last_touch_ms >= 35) {  // Poll XPT2046 at ~28 Hz (never hammer shared SPI2 bus!)
        last_touch_ms = millis();
        act = g_ui.update(ui_st);
    }

    // Handle discrete UI actions
    if (act.toggle_estop) {
        g_estop = !g_estop;
        g_seq_playing = false;
        if (g_estop) {
            g_torque_on = false;
            sendEspNowPacket(MsgType::ESTOP, nullptr, 0);
        } else {
            g_torque_on = true;
            CmdTorquePayload tp{1, 0x3F};
            sendEspNowPacket(MsgType::TORQUE_ENABLE, reinterpret_cast<const uint8_t*>(&tp), sizeof(tp));
        }
    }
    if (act.toggle_torque && !g_estop) {
        g_torque_on = !g_torque_on;
        g_seq_playing = false;
        CmdTorquePayload tp{static_cast<uint8_t>(g_torque_on ? 1 : 0), 0x3F};
        sendEspNowPacket(MsgType::TORQUE_ENABLE, reinterpret_cast<const uint8_t*>(&tp), sizeof(tp));
    }

    // 4. Read physical shortcuts (BOOT + peri_touchpad) + merge with UI actions
    const bool boot_pressed = (digitalRead(PIN_BOOT_BTN) == LOW);
    const bool hold_now     = boot_pressed || isTouchPressed(3) || act.touch_hold_imu;
    const bool home_now     = isTouchPressed(0);
    const bool save_now     = isTouchPressed(1);
    const bool play_now     = isTouchPressed(2);

    if ((home_now && !prev_home) || act.go_home) {
        g_seq_playing = false;
        sendEspNowPacket(MsgType::CMD_HOME, nullptr, 0);
        Serial.println("[CMD] HOME sent via ESP-NOW");
    }
    if (((save_now && !prev_save) || act.save_waypoint) && g_wp_count < MAX_WAYPOINTS) {
        for (uint8_t i = 0; i < NUM_JOINTS; ++i) g_waypoints[g_wp_count][i] = g_arm_joints[i];
        ++g_wp_count;
        Serial.printf("[SEQ] Saved waypoint #%u\n", g_wp_count);
    }
    if ((play_now && !prev_play) || act.toggle_play) {
        if (g_seq_playing) {
            g_seq_playing = false;
        } else if (g_wp_count > 0 && !g_estop) {
            g_seq_playing = true;
            g_seq_idx = 0;
            g_seq_next_ms = millis();
        }
    }
    if (act.clear_seq) {
        g_seq_playing = false;
        g_wp_count = 0;
    }
    if (act.jog_joint >= 0 && act.jog_joint < NUM_JOINTS && !g_estop) {
        g_seq_playing = false;
        float target[NUM_JOINTS];
        for (uint8_t i = 0; i < NUM_JOINTS; ++i) target[i] = g_arm_joints[i];
        target[act.jog_joint] += act.jog_delta_deg;
        sendJointTargets(target);
    }
    if (act.set_joint >= 0 && act.set_joint < NUM_JOINTS && !g_estop) {
        g_seq_playing = false;
        float target[NUM_JOINTS];
        for (uint8_t i = 0; i < NUM_JOINTS; ++i) target[i] = g_arm_joints[i];
        target[act.set_joint] = act.set_joint_deg;
        sendJointTargets(target);
    }
    if ((act.jog_dx_mm != 0.0f || act.jog_dy_mm != 0.0f || act.jog_dz_mm != 0.0f) && !g_estop) {
        g_seq_playing = false;
        float target[NUM_JOINTS];
        if (mecharmIK_XYZ(ui_st.tcp_x + act.jog_dx_mm,
                          ui_st.tcp_y + act.jog_dy_mm,
                          ui_st.tcp_z + act.jog_dz_mm,
                          g_arm_joints, target)) {
            sendJointTargets(target);
        } else {
            Serial.println("[IK] Target XYZ unreachable!");
        }
    }

    prev_home = home_now;
    prev_save = save_now;
    prev_play = play_now;

    // Latch anchor pose on Hold press (zero jump!)
    if (hold_now && !g_hold_active && !g_estop) {
        g_hold_active = true;
        g_seq_playing = false;
        for (uint8_t i = 0; i < NUM_JOINTS; ++i) g_anchor_joints[i] = g_arm_joints[i];
        g_anchor_roll  = g_roll;
        g_anchor_pitch = g_pitch;
        g_anchor_yaw   = g_yaw;
        Serial.println("[IMU] GRIP ON — moving arm wirelessly!");
    } else if (!hold_now && g_hold_active) {
        g_hold_active = false;
        Serial.println("[IMU] GRIP OFF — holding pose.");
    }

    // 5. Send ESP-NOW packets: 50 Hz IMU teleop, sequence runner, or 4 Hz heartbeat ping
    const uint32_t now_ms = millis();
    if (g_hold_active && g_imu_ok && g_link_ok && !g_estop) {
        if (now_ms - last_tx_ms >= 20) {
            last_tx_ms = now_ms;
            const float d_roll  = g_roll  - g_anchor_roll;
            const float d_pitch = g_pitch - g_anchor_pitch;
            const float d_yaw   = g_yaw   - g_anchor_yaw;

            const float target[NUM_JOINTS] = {
                g_anchor_joints[0] + d_yaw   * 1.1f,
                g_anchor_joints[1] + d_pitch * 0.9f,
                g_anchor_joints[2] - d_pitch * 0.6f,
                g_anchor_joints[3],
                g_anchor_joints[4] + d_pitch * 0.5f,
                g_anchor_joints[5] + d_roll  * 1.2f,
            };
            sendJointTargets(target);
        }
    } else if (g_seq_playing && g_link_ok && !g_estop) {
        if (now_ms >= g_seq_next_ms) {
            sendJointTargets(g_waypoints[g_seq_idx], 1200, 1);  // Native 100 Hz quintic spline on Atom!
            g_seq_idx = (g_seq_idx + 1) % g_wp_count;
            g_seq_next_ms = now_ms + 1450;  // 1.2 s quintic + 0.25 s dwell
        }
    } else if ((now_ms - last_tx_ms >= 250) && (now_ms - g_last_usb_cmd_ms > 600)) {
        // Only send background heartbeat PING when PC Studio USB bridge is idle (zero RF collision!)
        last_tx_ms = now_ms;
        sendEspNowPacket(MsgType::PING, nullptr, 0);
    }

    // 6. Render touchscreen UI at 20 Hz (zero flicker PSRAM sprite)
    if (now_ms - last_ui_ms >= 50) {
        last_ui_ms = now_ms;
        ui_st.hold_imu = g_hold_active;
        ui_st.estop    = g_estop;
        ui_st.torque_on = g_torque_on;
        ui_st.wp_count = g_wp_count;
        ui_st.seq_playing = g_seq_playing;
        ui_st.seq_idx  = g_seq_idx;
        g_ui.render(ui_st);
    }

    // 7. Status log at 2 Hz (only when PC Studio binary bridge is idle)
    if (now_ms - last_log_ms >= 500 && (now_ms - g_last_usb_cmd_ms > 3000)) {
        last_log_ms = now_ms;
        Serial.printf("[STATUS] Link=%s RTT=%.2f ms | IMU R=%+.1f P=%+.1f Y=%+.1f | Hold=%s | J1=%.1f J2=%.1f\n",
                      g_link_ok ? "OK" : "WAIT",
                      g_last_rtt_us / 1000.0f,
                      g_roll, g_pitch, g_yaw,
                      g_hold_active ? "ON" : "off",
                      g_arm_joints[0], g_arm_joints[1]);
    }
}
