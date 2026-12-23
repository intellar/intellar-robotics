/**
 * @file main_probe.cpp
 * @brief Step 1: MechArm 270 Servo Bus Discovery & 100 Hz SYNC_WRITE Validator.
 *
 * Flash onto M5Stack Atom (pio run -e atom_probe -t upload) and open
 * serial monitor at 115200 bps.
 */

#include <Arduino.h>
#include <math.h>
#include "board_mecharm270_atom.h"
#include "feetech_bus.h"

using namespace intellar;

static FeetechBus g_bus(Serial2);
static int        g_tx_pin = board::SERVO_UART_TX;
static int        g_rx_pin = board::SERVO_UART_RX;
static uint32_t   g_baud   = board::SERVO_UART_BAUD;

static void printHelp() {
    Serial.println();
    Serial.println("=== Intellar Robotics — MechArm 270 Servo Bus Probe (Step 1) ===");
    Serial.println("Commands:");
    Serial.println("  help                          Show this menu");
    Serial.println("  scan                          Auto-scan Atom pins & bauds for IDs 1..6");
    Serial.println("  pins <tx> <rx> <baud>         Manually set UART pins & baud");
    Serial.println("  mode <sts|scs>                Set protocol endianness (STS=LE, SCS=BE)");
    Serial.println("  read                          Read telemetry from IDs 1..6");
    Serial.println("  watch                         Stream positions at 10 Hz (any key to stop)");
    Serial.println("  torque <on|off> [id]          Enable/disable torque (all or single ID)");
    Serial.println("  sine <id|all> [deg] [hz] [s]  100 Hz SYNC_WRITE sine test (default 5deg 0.5Hz 4s)");
    Serial.println("  stop                          Emergency release torque on all servos");
    Serial.printf("Current config: TX=%d, RX=%d, BAUD=%lu, MODE=%s\n",
                  g_tx_pin, g_rx_pin, static_cast<unsigned long>(g_baud),
                  (g_bus.series() == ServoSeries::STS_LE) ? "STS (Little-Endian)" : "SCS (Big-Endian)");
    Serial.println("================================================================");
}

static void cmdRead() {
    Serial.println("ID | Status | Pos (ticks) | Angle (deg) | Load  | Volt   | Temp");
    Serial.println("---+--------+-------------+-------------+-------+--------+-----");
    for (uint8_t i = 0; i < board::NUM_JOINTS; ++i) {
        const uint8_t id = board::JOINT_IDS[i];
        ServoTelemetry t;
        if (g_bus.readTelemetry(id, t)) {
            const float deg = static_cast<float>(t.position) * g_bus.degPerTick();
            Serial.printf(" %u |   OK   |    %4u     |   %6.1f    | %+5d | %4.1f V | %2u C\n",
                          id, t.position, deg, t.load, t.voltage_dv / 10.0f, t.temp_c);
        } else {
            Serial.printf(" %u |  MISS  |      -      |      -      |   -   |   -    |  -\n", id);
        }
    }
}

static void cmdScan() {
    Serial.println("[SCAN] Searching candidate Atom UART pins and baud rates...");
    bool found_any = false;

    for (uint32_t baud : board::SCAN_BAUDS) {
        for (const auto& cand : board::SCAN_CANDIDATES) {
            g_bus.begin(baud, cand.rx, cand.tx);
            delay(5);

            uint8_t found_count = 0;
            uint8_t found_ids[board::NUM_JOINTS] = {0};

            for (uint8_t id = 1; id <= board::NUM_JOINTS; ++id) {
                if (g_bus.ping(id, 2000)) {
                    found_ids[found_count++] = id;
                }
            }

            if (found_count > 0) {
                found_any = true;
                Serial.printf("[FOUND] %s @ %lu bps -> %u servo(s):",
                              cand.label, static_cast<unsigned long>(baud), found_count);
                for (uint8_t k = 0; k < found_count; ++k) {
                    uint16_t model = 0;
                    g_bus.readModel(found_ids[k], model);
                    Serial.printf(" ID%u(model=0x%04X)", found_ids[k], model);
                }
                Serial.println();

                // Lock onto the first working configuration with the most servos
                g_tx_pin = cand.tx;
                g_rx_pin = cand.rx;
                g_baud   = baud;
                if (found_count == board::NUM_JOINTS) {
                    Serial.println("[SCAN] All 6 joints detected! Configuration locked.");
                    cmdRead();
                    return;
                }
            }
        }
    }

    // Restore best found or default config
    g_bus.begin(g_baud, g_rx_pin, g_tx_pin);
    if (!found_any) {
        Serial.println("[SCAN] No servos responded. Check arm power (12V) and Atom seating.");
    }
}

static void cmdWatch() {
    Serial.println("[WATCH] Streaming joint positions at 10 Hz. Press any key to stop...");
    while (!Serial.available()) {
        for (uint8_t i = 0; i < board::NUM_JOINTS; ++i) {
            ServoTelemetry t;
            if (g_bus.readTelemetry(board::JOINT_IDS[i], t)) {
                Serial.printf("J%u:%4u  ", board::JOINT_IDS[i], t.position);
            } else {
                Serial.printf("J%u:----  ", board::JOINT_IDS[i]);
            }
        }
        Serial.println();
        delay(100);
    }
    while (Serial.available()) Serial.read();
    Serial.println("[WATCH] Stopped.");
}

static void cmdSine(const String& target, float amp_deg, float freq_hz, float duration_s) {
    // Safety clamps for bench testing
    amp_deg    = constrain(amp_deg, 1.0f, 15.0f);
    freq_hz    = constrain(freq_hz, 0.1f, 2.0f);
    duration_s = constrain(duration_s, 1.0f, 15.0f);

    uint8_t  ids[board::NUM_JOINTS];
    uint16_t base_pos[board::NUM_JOINTS];
    uint8_t  count = 0;

    if (target.equalsIgnoreCase("all")) {
        for (uint8_t i = 0; i < board::NUM_JOINTS; ++i) {
            ids[count++] = board::JOINT_IDS[i];
        }
    } else {
        const int id = target.toInt();
        if (id < 1 || id > board::NUM_JOINTS) {
            Serial.println("[ERR] Invalid joint ID (use 1..6 or 'all').");
            return;
        }
        ids[0] = static_cast<uint8_t>(id);
        count = 1;
    }

    // Read current positions first so motion starts seamlessly without jump
    for (uint8_t i = 0; i < count; ++i) {
        ServoTelemetry t;
        if (!g_bus.readTelemetry(ids[i], t)) {
            Serial.printf("[ERR] Cannot read initial position of ID %u. Aborting.\n", ids[i]);
            return;
        }
        base_pos[i] = t.position;
    }

    const float amp_ticks = amp_deg / g_bus.degPerTick();
    const uint16_t max_t  = g_bus.maxTicks();

    Serial.printf("[SINE] 100 Hz SYNC_WRITE test on %u servo(s): +/-%.1f deg (%.1f ticks), %.2f Hz, %.1f s\n",
                  count, amp_deg, amp_ticks, freq_hz, duration_s);
    Serial.println("[SINE] Send any key to abort immediately.");

    g_bus.setTorqueAll(ids, count, true);

    static constexpr uint32_t PERIOD_US = 10000;  // 100 Hz
    const uint32_t total_steps = static_cast<uint32_t>(duration_s * 100.0f);

    uint32_t min_tx_us = 0xFFFFFFFF;
    uint32_t max_tx_us = 0;
    uint64_t sum_tx_us = 0;
    int32_t  max_jitter_us = 0;

    uint32_t next_tick = micros();
    uint16_t cmd_pos[board::NUM_JOINTS];

    for (uint32_t step = 0; step <= total_steps; ++step) {
        if (Serial.available()) {
            while (Serial.available()) Serial.read();
            Serial.println("[SINE] Aborted by user!");
            break;
        }

        const float t_sec = static_cast<float>(step) * 0.01f;
        const float offset = amp_ticks * sinf(2.0f * PI * freq_hz * t_sec);

        for (uint8_t i = 0; i < count; ++i) {
            const float target_f = constrain(static_cast<float>(base_pos[i]) + offset, 0.0f, static_cast<float>(max_t));
            cmd_pos[i] = static_cast<uint16_t>(target_f + 0.5f);
        }

        const uint32_t tx_us = g_bus.syncWritePositions(ids, cmd_pos, count, 0, 0);
        if (tx_us < min_tx_us) min_tx_us = tx_us;
        if (tx_us > max_tx_us) max_tx_us = tx_us;
        sum_tx_us += tx_us;

        next_tick += PERIOD_US;
        const int32_t remain = static_cast<int32_t>(next_tick - micros());
        if (remain > 0) {
            delayMicroseconds(static_cast<uint32_t>(remain));
        } else {
            const int32_t late = -remain;
            if (late > max_jitter_us) max_jitter_us = late;
        }
    }

    // Return smoothly to base position
    g_bus.syncWritePositions(ids, base_pos, count, 0, 0);

    const uint32_t avg_tx = static_cast<uint32_t>(sum_tx_us / (total_steps + 1));
    Serial.printf("[SINE] Done! SYNC_WRITE TX time: min=%lu us, avg=%lu us, max=%lu us | max overrun=%ld us\n",
                  static_cast<unsigned long>(min_tx_us),
                  static_cast<unsigned long>(avg_tx),
                  static_cast<unsigned long>(max_tx_us),
                  static_cast<long>(max_jitter_us));
}

static void handleCommand(String line) {
    line.trim();
    if (line.isEmpty()) return;

    // Split into up to 5 whitespace-separated tokens
    String tok[5];
    int n = 0;
    int pos = 0;
    while (pos < static_cast<int>(line.length()) && n < 5) {
        while (pos < static_cast<int>(line.length()) && line[pos] == ' ') ++pos;
        const int start = pos;
        while (pos < static_cast<int>(line.length()) && line[pos] != ' ') ++pos;
        if (pos > start) {
            tok[n++] = line.substring(start, pos);
        }
    }
    if (n == 0) return;

    const String& cmd = tok[0];
    if (cmd.equalsIgnoreCase("help")) {
        printHelp();
    } else if (cmd.equalsIgnoreCase("scan")) {
        cmdScan();
    } else if (cmd.equalsIgnoreCase("pins") && n >= 4) {
        g_tx_pin = tok[1].toInt();
        g_rx_pin = tok[2].toInt();
        g_baud   = static_cast<uint32_t>(tok[3].toInt());
        g_bus.begin(g_baud, g_rx_pin, g_tx_pin);
        Serial.printf("[OK] UART set to TX=%d, RX=%d, BAUD=%lu\n",
                      g_tx_pin, g_rx_pin, static_cast<unsigned long>(g_baud));
    } else if (cmd.equalsIgnoreCase("mode") && n >= 2) {
        if (tok[1].equalsIgnoreCase("sts")) {
            g_bus.setSeries(ServoSeries::STS_LE);
            Serial.println("[OK] Mode set to STS (Little-Endian, 0..4095)");
        } else if (tok[1].equalsIgnoreCase("scs")) {
            g_bus.setSeries(ServoSeries::SCS_BE);
            Serial.println("[OK] Mode set to SCS (Big-Endian, 0..1023)");
        } else {
            Serial.println("[ERR] Use: mode sts | mode scs");
        }
    } else if (cmd.equalsIgnoreCase("read")) {
        cmdRead();
    } else if (cmd.equalsIgnoreCase("watch")) {
        cmdWatch();
    } else if (cmd.equalsIgnoreCase("torque") && n >= 2) {
        const bool en = tok[1].equalsIgnoreCase("on") || tok[1] == "1";
        if (n >= 3) {
            const uint8_t id = static_cast<uint8_t>(tok[2].toInt());
            const bool ok = g_bus.setTorque(id, en);
            Serial.printf("[%s] Torque ID %u -> %s\n", ok ? "OK" : "ERR", id, en ? "ON" : "OFF");
        } else {
            g_bus.setTorqueAll(board::JOINT_IDS, board::NUM_JOINTS, en);
            Serial.printf("[OK] Torque ALL -> %s\n", en ? "ON" : "OFF");
        }
    } else if (cmd.equalsIgnoreCase("sine") && n >= 2) {
        const float amp  = (n >= 3) ? tok[2].toFloat() : 5.0f;
        const float freq = (n >= 4) ? tok[3].toFloat() : 0.5f;
        const float dur  = (n >= 5) ? tok[4].toFloat() : 4.0f;
        cmdSine(tok[1], amp, freq, dur);
    } else if (cmd.equalsIgnoreCase("stop")) {
        g_bus.setTorqueAll(board::JOINT_IDS, board::NUM_JOINTS, false);
        Serial.println("[STOP] Torque released on all servos.");
    } else {
        Serial.println("[ERR] Unknown command. Type 'help'.");
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    g_bus.begin(g_baud, g_rx_pin, g_tx_pin);
    printHelp();
    Serial.print("> ");
}

void loop() {
    static String input;
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (!input.isEmpty()) {
                Serial.println();
                handleCommand(input);
                input = "";
                Serial.print("> ");
            }
        } else if (c == '\b' || c == 127) {
            if (!input.isEmpty()) {
                input.remove(input.length() - 1);
                Serial.print("\b \b");
            }
        } else {
            input += c;
            Serial.print(c);
        }
    }
}
