#pragma once

#include <stdint.h>
#include "intellar_protocol.h"

namespace pendant {

enum class UiTab : uint8_t {
    IMU    = 0,
    JOINTS = 1,
    XYZ    = 2,
    SEQ    = 3,
};

struct UiState {
    bool     link_ok      = false;
    float    rtt_ms       = 0.0f;
    bool     estop        = false;
    bool     torque_on    = true;
    bool     hold_imu     = false;
    bool     imu_ok       = false;
    float    roll         = 0.0f;
    float    pitch        = 0.0f;
    float    yaw          = 0.0f;
    float    joints[6]    = {0};
    float    tcp_x        = 0.0f;
    float    tcp_y        = 0.0f;
    float    tcp_z        = 0.0f;
    float    bus_volts    = 0.0f;
    uint8_t  max_temp_c   = 0;
    uint8_t  wp_count     = 0;
    bool     seq_playing  = false;
    uint8_t  seq_idx      = 0;
};

struct UiAction {
    bool    toggle_estop   = false;
    bool    toggle_torque  = false;
    bool    go_home        = false;
    bool    save_waypoint  = false;
    bool    toggle_play    = false;
    bool    clear_seq      = false;
    bool    touch_hold_imu = false;  // Continuous while finger is on HOLD IMU button
    int8_t  jog_joint      = -1;     // 0..5 if a joint +/- button was tapped
    float   jog_delta_deg  = 0.0f;
    int8_t  set_joint      = -1;     // 0..5 if an LVGL joint slider was dragged
    float   set_joint_deg  = 0.0f;
    float   jog_dx_mm      = 0.0f;   // Non-zero if an XYZ button was tapped
    float   jog_dy_mm      = 0.0f;
    float   jog_dz_mm      = 0.0f;
};

class PendantUI {
public:
    bool begin();
    UiAction update(const UiState& st);
    void render(const UiState& st);

    UiTab activeTab() const { return _tab; }

private:
    bool     _ready        = false;
    UiTab    _tab          = UiTab::IMU;
    float    _step_deg     = 10.0f;
    float    _step_mm      = 15.0f;
    bool     _prev_touched = false;
    uint32_t _last_tap_ms  = 0;

    void _drawHeader(const UiState& st);
    void _drawTabs();
    void _drawImuTab(const UiState& st);
    void _drawJointsTab(const UiState& st);
    void _drawXyzTab(const UiState& st);
    void _drawSeqTab(const UiState& st);
};

} // namespace pendant
