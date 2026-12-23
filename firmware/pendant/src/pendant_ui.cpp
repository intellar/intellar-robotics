/**
 * @file pendant_ui.cpp
 * @brief Modern LVGL 9 Teach Pendant UI backed by LovyanGFX (ILI9341 + XPT2046).
 *
 * Uses partial-refresh dirty-rectangle rendering (~16 KB SRAM line buffer)
 * so ESP-NOW (50 Hz) + IMU (100 Hz) stay completely unblocked.
 */

#include "pendant_ui.h"
#include "hal/board_config.h"
#include "mecharm_ik.h"
#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <lgfx/v1/panel/Panel_ILI9341.hpp>
#include <lgfx/v1/touch/Touch_XPT2046.hpp>
#include <lvgl.h>
#include <math.h>

namespace pendant {

// ---------------------------------------------------------------------------
// LovyanGFX Hardware Display + XPT2046 Touch Backend
// ---------------------------------------------------------------------------
class LGFX_Pendant : public lgfx::LGFX_Device {
    lgfx::Bus_SPI        _spi;
    lgfx::Panel_ILI9341  _panel;
    lgfx::Touch_XPT2046  _touch;

public:
    LGFX_Pendant() {
        {
            auto cfg = _spi.config();
            cfg.spi_host   = SPI2_HOST;
            cfg.spi_mode   = 0;
            cfg.spi_3wire  = false;
            cfg.freq_write = 40000000;
            cfg.freq_read  = 16000000;
            cfg.pin_sclk   = hal::PIN_TFT_SCLK;
            cfg.pin_mosi   = hal::PIN_TFT_MOSI;
            cfg.pin_miso   = hal::PIN_TFT_MISO;
            cfg.pin_dc     = hal::PIN_TFT_DC;
            _spi.config(cfg);
        }
        _panel.setBus(&_spi);
        {
            auto cfg = _panel.config();
            cfg.pin_cs          = hal::PIN_TFT_CS;
            cfg.pin_rst         = -1;
            cfg.panel_width     = 240;
            cfg.panel_height    = 320;
            cfg.offset_rotation = 0;
            _panel.config(cfg);
        }
        {
            auto tc = _touch.config();
            tc.freq            = 1000000;
            tc.spi_host        = SPI2_HOST;
            tc.pin_sclk        = hal::PIN_TFT_SCLK;
            tc.pin_mosi        = hal::PIN_TFT_MOSI;
            tc.pin_miso        = hal::PIN_TFT_MISO;
            tc.pin_cs          = hal::PIN_TOUCH_CS;
            tc.bus_shared      = true;
            tc.pin_int         = -1;
            tc.x_min           = 300;
            tc.x_max           = 3900;
            tc.y_min           = 200;
            tc.y_max           = 3700;
            tc.offset_rotation = 2;
            _touch.config(tc);
            _panel.setTouch(&_touch);
        }
        setPanel(&_panel);
    }
};

static LGFX_Pendant g_lcd;
static constexpr uint32_t SCR_W = 320;
static constexpr uint32_t SCR_H = 240;
static constexpr uint32_t BUF_LINES = 32;
static lv_color16_t g_draw_buf[SCR_W * BUF_LINES];

// Pending actions emitted by LVGL callbacks
static UiAction g_pending{};
static bool     g_lv_hold_imu = false;
static float    g_xyz_step_mm = 15.0f;
static bool     g_slider_dragging[6] = {false};

// LVGL Widget handles updated from live telemetry
static lv_obj_t* g_lbl_link     = nullptr;
static lv_obj_t* g_lbl_telem    = nullptr;
static lv_obj_t* g_btn_stop     = nullptr;
static lv_obj_t* g_lbl_stop     = nullptr;
static lv_obj_t* g_arc_imu      = nullptr;
static lv_obj_t* g_lbl_rpy      = nullptr;
static lv_obj_t* g_btn_hold     = nullptr;
static lv_obj_t* g_lbl_hold     = nullptr;
static lv_obj_t* g_btn_torque   = nullptr;
static lv_obj_t* g_lbl_torque   = nullptr;
static lv_obj_t* g_sliders[6]   = {nullptr};
static lv_obj_t* g_sl_lbls[6]   = {nullptr};
static lv_obj_t* g_lbl_xyz      = nullptr;
static lv_obj_t* g_lbl_xyz_step = nullptr;
static lv_obj_t* g_bar_seq      = nullptr;
static lv_obj_t* g_lbl_seq      = nullptr;
static lv_obj_t* g_btn_play     = nullptr;
static lv_obj_t* g_lbl_play     = nullptr;

// Palette helpers
static inline lv_color_t colHex(uint32_t c) { return lv_color_hex(c); }

// ---------------------------------------------------------------------------
// LVGL Display Flush & XPT2046 Touch Indev Callbacks
// ---------------------------------------------------------------------------
static void lv_disp_flush_cb(lv_display_t* disp, const lv_area_t* area, uint8_t* px_map) {
    const uint32_t w = static_cast<uint32_t>(area->x2 - area->x1 + 1);
    const uint32_t h = static_cast<uint32_t>(area->y2 - area->y1 + 1);
    g_lcd.pushImage(area->x1, area->y1, w, h, reinterpret_cast<const uint16_t*>(px_map));
    lv_display_flush_ready(disp);
}

static uint32_t lv_tick_cb(void) {
    return millis();
}

static void lv_touch_read_cb(lv_indev_t* /*indev*/, lv_indev_data_t* data) {
    static int32_t last_x = 0, last_y = 0;
    static uint8_t stable = 0;

    lgfx::touch_point_t raw_tp{};
    lgfx::touch_point_t tp{};
    bool valid = false;
    if (g_lcd.getTouchRaw(&raw_tp, 1) > 0) {
        if (raw_tp.x > 220 && raw_tp.x < 3880 && raw_tp.y > 220 && raw_tp.y < 3880) {
            if (g_lcd.getTouch(&tp, 1) > 0) {
                valid = true;
            }
        }
    }

    if (valid) {
        if (stable < 4) ++stable;
        if (stable >= 2) {
            // Shield Intellar ILI9341 + XPT2046 mirror X+Y
            last_x = static_cast<int32_t>(SCR_W) - 1 - tp.x;
            last_y = static_cast<int32_t>(SCR_H) - 1 - tp.y;
            data->state = LV_INDEV_STATE_PRESSED;
            data->point.x = last_x;
            data->point.y = last_y;
            return;
        }
    } else {
        stable = 0;
    }

    data->state = LV_INDEV_STATE_RELEASED;
    data->point.x = last_x;
    data->point.y = last_y;
}

// ---------------------------------------------------------------------------
// Helper to style modern rounded cards & buttons
// ---------------------------------------------------------------------------
static lv_obj_t* makeModernBtn(lv_obj_t* parent, const char* txt, int w, int h,
                               uint32_t bg_hex, uint32_t txt_hex,
                               lv_event_cb_t cb, void* user_data = nullptr,
                               int radius = 10, const lv_font_t* font = &lv_font_montserrat_14) {
    lv_obj_t* btn = lv_button_create(parent);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_radius(btn, radius, 0);
    lv_obj_set_style_bg_color(btn, colHex(bg_hex), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_border_color(btn, colHex(0x2B3A55), 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_pad_all(btn, 2, 0);

    lv_obj_t* lbl = lv_label_create(btn);
    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_color(lbl, colHex(txt_hex), 0);
    lv_obj_set_style_text_font(lbl, font, 0);
    lv_obj_center(lbl);

    if (cb) lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    return btn;
}

// ---------------------------------------------------------------------------
// LVGL Event Callbacks
// ---------------------------------------------------------------------------
static void cbStop(lv_event_t*)   { g_pending.toggle_estop  = true; }
static void cbHome(lv_event_t*)   { g_pending.go_home       = true; }
static void cbTorque(lv_event_t*) { g_pending.toggle_torque = true; }
static void cbSaveWp(lv_event_t*) { g_pending.save_waypoint = true; }
static void cbPlay(lv_event_t*)   { g_pending.toggle_play   = true; }
static void cbClear(lv_event_t*)  { g_pending.clear_seq     = true; }

static void cbHoldImu(lv_event_t* e) {
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) {
        g_lv_hold_imu = true;
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        g_lv_hold_imu = false;
    }
}

static void cbSlider(lv_event_t* e) {
    const int idx = static_cast<int>(reinterpret_cast<intptr_t>(lv_event_get_user_data(e)));
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) {
        g_slider_dragging[idx] = true;
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        g_slider_dragging[idx] = false;
    } else if (code == LV_EVENT_VALUE_CHANGED) {
        lv_obj_t* sl = static_cast<lv_obj_t*>(lv_event_get_target(e));
        const int val = lv_slider_get_value(sl);
        g_pending.set_joint = static_cast<int8_t>(idx);
        g_pending.set_joint_deg = static_cast<float>(val);
        if (g_sl_lbls[idx]) {
            lv_label_set_text_fmt(g_sl_lbls[idx], "J%d %+d°", idx + 1, val);
        }
    }
}

static void cbXyzJog(lv_event_t* e) {
    const int code = static_cast<int>(reinterpret_cast<intptr_t>(lv_event_get_user_data(e)));
    if (code == 1)      g_pending.jog_dx_mm = +g_xyz_step_mm;
    else if (code == 2) g_pending.jog_dx_mm = -g_xyz_step_mm;
    else if (code == 3) g_pending.jog_dy_mm = +g_xyz_step_mm;
    else if (code == 4) g_pending.jog_dy_mm = -g_xyz_step_mm;
    else if (code == 5) g_pending.jog_dz_mm = +g_xyz_step_mm;
    else if (code == 6) g_pending.jog_dz_mm = -g_xyz_step_mm;
}

static void cbXyzStep(lv_event_t*) {
    g_xyz_step_mm = (g_xyz_step_mm < 10.0f) ? 15.0f : (g_xyz_step_mm < 25.0f ? 30.0f : 5.0f);
    if (g_lbl_xyz_step) {
        lv_label_set_text_fmt(g_lbl_xyz_step, "PAS: %d mm", static_cast<int>(g_xyz_step_mm));
    }
}

// ---------------------------------------------------------------------------
// Build the 4-Tab Modern LVGL 9 Interface
// ---------------------------------------------------------------------------
static void buildUiTree() {
    lv_obj_t* scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, colHex(0x070B12), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    // 1. Top Status Bar (320 x 28)
    lv_obj_t* top = lv_obj_create(scr);
    lv_obj_set_size(top, 320, 28);
    lv_obj_align(top, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(top, colHex(0x0E1525), 0);
    lv_obj_set_style_border_side(top, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_width(top, 1, 0);
    lv_obj_set_style_border_color(top, colHex(0x233048), 0);
    lv_obj_set_style_radius(top, 0, 0);
    lv_obj_set_style_pad_hor(top, 8, 0);
    lv_obj_set_style_pad_ver(top, 0, 0);
    lv_obj_remove_flag(top, LV_OBJ_FLAG_SCROLLABLE);

    g_lbl_link = lv_label_create(top);
    lv_label_set_text(g_lbl_link, "ESP-NOW ...");
    lv_obj_set_style_text_font(g_lbl_link, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_lbl_link, colHex(0xF59E0B), 0);
    lv_obj_align(g_lbl_link, LV_ALIGN_LEFT_MID, 0, 0);

    g_lbl_telem = lv_label_create(top);
    lv_label_set_text(g_lbl_telem, "7.4V  --°C");
    lv_obj_set_style_text_font(g_lbl_telem, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_lbl_telem, colHex(0x38BDF8), 0);
    lv_obj_align(g_lbl_telem, LV_ALIGN_CENTER, -4, 0);

    g_btn_stop = makeModernBtn(top, "STOP", 66, 22, 0xF43F5E, 0xFFFFFF, cbStop, nullptr, 11, &lv_font_montserrat_12);
    lv_obj_align(g_btn_stop, LV_ALIGN_RIGHT_MID, 0, 0);
    g_lbl_stop = lv_obj_get_child(g_btn_stop, 0);

    // 2. Bottom-Bar Tabview (320 x 212)
    lv_obj_t* tv = lv_tabview_create(scr);
    lv_tabview_set_tab_bar_position(tv, LV_DIR_BOTTOM);
    lv_tabview_set_tab_bar_size(tv, 34);
    lv_obj_set_size(tv, 320, 212);
    lv_obj_align(tv, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(tv, colHex(0x070B12), 0);

    lv_obj_t* tab_bar = lv_tabview_get_tab_bar(tv);
    lv_obj_set_style_bg_color(tab_bar, colHex(0x0E1525), 0);
    lv_obj_set_style_border_side(tab_bar, LV_BORDER_SIDE_TOP, 0);
    lv_obj_set_style_border_width(tab_bar, 1, 0);
    lv_obj_set_style_border_color(tab_bar, colHex(0x233048), 0);
    lv_obj_set_style_text_font(tab_bar, &lv_font_montserrat_14, 0);

    lv_obj_t* t_imu    = lv_tabview_add_tab(tv, "IMU");
    lv_obj_t* t_joints = lv_tabview_add_tab(tv, "AXES");
    lv_obj_t* t_xyz    = lv_tabview_add_tab(tv, "XYZ");
    lv_obj_t* t_seq    = lv_tabview_add_tab(tv, "SEQ");

    for (lv_obj_t* t : {t_imu, t_joints, t_xyz, t_seq}) {
        lv_obj_set_style_pad_all(t, 6, 0);
        lv_obj_remove_flag(t, LV_OBJ_FLAG_SCROLLABLE);
    }

    // --- TAB 1: IMU ---
    lv_obj_t* card_imu = lv_obj_create(t_imu);
    lv_obj_set_size(card_imu, 150, 164);
    lv_obj_align(card_imu, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_bg_color(card_imu, colHex(0x111827), 0);
    lv_obj_set_style_border_color(card_imu, colHex(0x233048), 0);
    lv_obj_set_style_radius(card_imu, 12, 0);
    lv_obj_set_style_pad_all(card_imu, 6, 0);
    lv_obj_remove_flag(card_imu, LV_OBJ_FLAG_SCROLLABLE);

    g_arc_imu = lv_arc_create(card_imu);
    lv_obj_set_size(g_arc_imu, 114, 114);
    lv_obj_align(g_arc_imu, LV_ALIGN_TOP_MID, 0, 2);
    lv_arc_set_range(g_arc_imu, 0, 60);
    lv_arc_set_value(g_arc_imu, 0);
    lv_arc_set_bg_angles(g_arc_imu, 135, 45);
    lv_obj_remove_style(g_arc_imu, nullptr, LV_PART_KNOB);
    lv_obj_remove_flag(g_arc_imu, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_color(g_arc_imu, colHex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_arc_color(g_arc_imu, colHex(0x38BDF8), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(g_arc_imu, 10, LV_PART_MAIN);
    lv_obj_set_style_arc_width(g_arc_imu, 10, LV_PART_INDICATOR);

    lv_obj_t* lbl_gyro = lv_label_create(g_arc_imu);
    lv_label_set_text(lbl_gyro, "GYRO");
    lv_obj_set_style_text_font(lbl_gyro, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_gyro, colHex(0x848EA3), 0);
    lv_obj_center(lbl_gyro);

    g_lbl_rpy = lv_label_create(card_imu);
    lv_label_set_text(g_lbl_rpy, "R 0  P 0  Y 0");
    lv_obj_set_style_text_font(g_lbl_rpy, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_lbl_rpy, colHex(0xE2E8F0), 0);
    lv_obj_align(g_lbl_rpy, LV_ALIGN_BOTTOM_MID, 0, -2);

    g_btn_hold = makeModernBtn(t_imu, "HOLD IMU", 148, 102, 0x16243A, 0x38BDF8, nullptr, nullptr, 14, &lv_font_montserrat_16);
    lv_obj_align(g_btn_hold, LV_ALIGN_TOP_RIGHT, 0, 2);
    lv_obj_set_style_border_color(g_btn_hold, colHex(0x38BDF8), 0);
    lv_obj_set_style_border_width(g_btn_hold, 2, 0);
    lv_obj_add_event_cb(g_btn_hold, cbHoldImu, LV_EVENT_ALL, nullptr);
    g_lbl_hold = lv_obj_get_child(g_btn_hold, 0);

    lv_obj_t* btn_home_imu = makeModernBtn(t_imu, "HOME", 71, 54, 0x1E293B, 0xF1F5F9, cbHome, nullptr, 12);
    lv_obj_align(btn_home_imu, LV_ALIGN_BOTTOM_RIGHT, -77, -2);

    g_btn_torque = makeModernBtn(t_imu, "FIXE", 71, 54, 0x1E293B, 0x10B981, cbTorque, nullptr, 12);
    lv_obj_align(g_btn_torque, LV_ALIGN_BOTTOM_RIGHT, 0, -2);
    g_lbl_torque = lv_obj_get_child(g_btn_torque, 0);

    // --- TAB 2: AXES (6 Real Interactive LVGL Sliders) ---
    for (int i = 0; i < 6; ++i) {
        const int col = i % 2;
        const int row = i / 2;
        const int x = col * 156;
        const int y = row * 46;

        lv_obj_t* cell = lv_obj_create(t_joints);
        lv_obj_set_size(cell, 150, 42);
        lv_obj_set_pos(cell, x, y);
        lv_obj_set_style_bg_color(cell, colHex(0x111827), 0);
        lv_obj_set_style_border_color(cell, colHex(0x233048), 0);
        lv_obj_set_style_radius(cell, 9, 0);
        lv_obj_set_style_pad_hor(cell, 8, 0);
        lv_obj_set_style_pad_ver(cell, 4, 0);
        lv_obj_remove_flag(cell, LV_OBJ_FLAG_SCROLLABLE);

        g_sl_lbls[i] = lv_label_create(cell);
        lv_label_set_text_fmt(g_sl_lbls[i], "J%d  0°", i + 1);
        lv_obj_set_style_text_font(g_sl_lbls[i], &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(g_sl_lbls[i], colHex(0x38BDF8), 0);
        lv_obj_align(g_sl_lbls[i], LV_ALIGN_TOP_LEFT, 0, -2);

        g_sliders[i] = lv_slider_create(cell);
        lv_obj_set_size(g_sliders[i], 130, 10);
        lv_obj_align(g_sliders[i], LV_ALIGN_BOTTOM_MID, 0, -2);
        lv_slider_set_range(g_sliders[i], static_cast<int>(J_MIN[i]), static_cast<int>(J_MAX[i]));
        lv_slider_set_value(g_sliders[i], 0, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(g_sliders[i], colHex(0x1E293B), LV_PART_MAIN);
        lv_obj_set_style_bg_color(g_sliders[i], colHex(0x38BDF8), LV_PART_INDICATOR);
        lv_obj_set_style_bg_color(g_sliders[i], colHex(0xF8FAFC), LV_PART_KNOB);
        lv_obj_set_style_pad_all(g_sliders[i], 3, LV_PART_KNOB);
        lv_obj_add_event_cb(g_sliders[i], cbSlider, LV_EVENT_ALL, reinterpret_cast<void*>(static_cast<intptr_t>(i)));
    }

    lv_obj_t* btn_home_j = makeModernBtn(t_joints, "HOME TOUS LES AXES", 306, 26, 0x1E293B, 0x38BDF8, cbHome, nullptr, 9, &lv_font_montserrat_12);
    lv_obj_align(btn_home_j, LV_ALIGN_BOTTOM_MID, 0, 0);

    // --- TAB 3: XYZ CARTESIAN ---
    auto mkXyz = [&](const char* txt, int x, int y, int w, int h, uint32_t col, int code) {
        lv_obj_t* b = makeModernBtn(t_xyz, txt, w, h, 0x1E293B, col, cbXyzJog, reinterpret_cast<void*>(static_cast<intptr_t>(code)), 10);
        lv_obj_set_pos(b, x, y);
    };
    mkXyz("+X", 58,  2, 54, 40, 0xFB7185, 1);
    mkXyz("-X", 58, 90, 54, 40, 0xFB7185, 2);
    mkXyz("+Y",  0, 46, 54, 40, 0x34D399, 3);
    mkXyz("-Y",116, 46, 54, 40, 0x34D399, 4);
    lv_obj_t* b_chome = makeModernBtn(t_xyz, "HOME", 54, 40, 0x0B445B, 0x38BDF8, cbHome, nullptr, 12, &lv_font_montserrat_12);
    lv_obj_set_pos(b_chome, 58, 46);

    mkXyz("+Z HAUT", 182,  2, 124, 40, 0x38BDF8, 5);
    mkXyz("-Z BAS",  182, 46, 124, 40, 0x38BDF8, 6);

    lv_obj_t* b_step = makeModernBtn(t_xyz, "PAS: 15 mm", 124, 40, 0x111827, 0x38BDF8, cbXyzStep, nullptr, 10);
    lv_obj_set_pos(b_step, 182, 90);
    g_lbl_xyz_step = lv_obj_get_child(b_step, 0);

    lv_obj_t* xyz_bar = lv_obj_create(t_xyz);
    lv_obj_set_size(xyz_bar, 306, 28);
    lv_obj_align(xyz_bar, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(xyz_bar, colHex(0x111827), 0);
    lv_obj_set_style_border_color(xyz_bar, colHex(0x233048), 0);
    lv_obj_set_style_radius(xyz_bar, 8, 0);
    lv_obj_set_style_pad_all(xyz_bar, 2, 0);
    g_lbl_xyz = lv_label_create(xyz_bar);
    lv_label_set_text(g_lbl_xyz, "X +173   Y +0   Z +243 mm");
    lv_obj_set_style_text_font(g_lbl_xyz, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_lbl_xyz, colHex(0xF1F5F9), 0);
    lv_obj_center(g_lbl_xyz);

    // --- TAB 4: SEQUENCES ---
    lv_obj_t* card_seq = lv_obj_create(t_seq);
    lv_obj_set_size(card_seq, 306, 54);
    lv_obj_align(card_seq, LV_ALIGN_TOP_MID, 0, 2);
    lv_obj_set_style_bg_color(card_seq, colHex(0x111827), 0);
    lv_obj_set_style_border_color(card_seq, colHex(0x233048), 0);
    lv_obj_set_style_radius(card_seq, 10, 0);
    lv_obj_set_style_pad_all(card_seq, 8, 0);

    g_lbl_seq = lv_label_create(card_seq);
    lv_label_set_text(g_lbl_seq, "SEQUENCE : 0 / 12 POINTS");
    lv_obj_set_style_text_font(g_lbl_seq, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_lbl_seq, colHex(0xF1F5F9), 0);
    lv_obj_align(g_lbl_seq, LV_ALIGN_TOP_MID, 0, -2);

    g_bar_seq = lv_bar_create(card_seq);
    lv_obj_set_size(g_bar_seq, 280, 10);
    lv_obj_align(g_bar_seq, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_bar_set_range(g_bar_seq, 0, 12);
    lv_bar_set_value(g_bar_seq, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(g_bar_seq, colHex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_bar_seq, colHex(0x38BDF8), LV_PART_INDICATOR);

    lv_obj_t* b_save = makeModernBtn(t_seq, "+ SAUVER", 148, 46, 0x38BDF8, 0x070B12, cbSaveWp, nullptr, 12, &lv_font_montserrat_16);
    lv_obj_set_pos(b_save, 0, 64);

    g_btn_play = makeModernBtn(t_seq, "LIRE", 148, 46, 0x10B981, 0x070B12, cbPlay, nullptr, 12, &lv_font_montserrat_16);
    lv_obj_set_pos(g_btn_play, 158, 64);
    g_lbl_play = lv_obj_get_child(g_btn_play, 0);

    lv_obj_t* b_shome = makeModernBtn(t_seq, "HOME", 148, 44, 0x1E293B, 0xF1F5F9, cbHome, nullptr, 12);
    lv_obj_set_pos(b_shome, 0, 118);

    lv_obj_t* b_clr = makeModernBtn(t_seq, "EFFACER", 148, 44, 0x1E293B, 0xF43F5E, cbClear, nullptr, 12);
    lv_obj_set_pos(b_clr, 158, 118);
}

// ---------------------------------------------------------------------------
// Public Interface
// ---------------------------------------------------------------------------
bool PendantUI::begin() {
    if (hal::PIN_TFT_BL >= 0) {
        pinMode(hal::PIN_TFT_BL, OUTPUT);
        digitalWrite(hal::PIN_TFT_BL, HIGH);
    }
    if (hal::PIN_TFT_RST >= 0) {
        pinMode(hal::PIN_TFT_CS, OUTPUT);
        digitalWrite(hal::PIN_TFT_CS, HIGH);
        pinMode(hal::PIN_TFT_RST, OUTPUT);
        digitalWrite(hal::PIN_TFT_RST, LOW);
        delay(20);
        digitalWrite(hal::PIN_TFT_RST, HIGH);
        delay(120);
    }

    if (!g_lcd.init()) {
        Serial.println("[UI] ILI9341 init failed!");
        return false;
    }
    g_lcd.setRotation(1);
    g_lcd.setSwapBytes(true);  // Match LVGL little-endian RGB565
    g_lcd.invertDisplay(false);
    g_lcd.fillScreen(0x0000);
    if (g_lcd.panel()->getTouch() != nullptr) {
        g_lcd.panel()->touchCalibrate();
    }

    lv_init();
    lv_tick_set_cb(lv_tick_cb);

    lv_display_t* disp = lv_display_create(SCR_W, SCR_H);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_flush_cb(disp, lv_disp_flush_cb);
    lv_display_set_buffers(disp, g_draw_buf, nullptr, sizeof(g_draw_buf), LV_DISPLAY_RENDER_MODE_PARTIAL);

    lv_indev_t* indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, lv_touch_read_cb);

    buildUiTree();
    _ready = true;
    Serial.println("[UI] LVGL 9 + LovyanGFX ready (partial refresh).");
    return true;
}

UiAction PendantUI::update(const UiState& /*st*/) {
    UiAction out{};
    if (!_ready) return out;

    lv_timer_handler();
    out = g_pending;
    out.touch_hold_imu = g_lv_hold_imu;
    g_pending = UiAction{};
    return out;
}

void PendantUI::render(const UiState& st) {
    if (!_ready) return;

    // Header telemetry (use snprintf so floats format cleanly without LV_USE_FLOAT)
    char buf[32];
    if (st.link_ok) {
        snprintf(buf, sizeof(buf), "NOW %.1fms", st.rtt_ms);
        lv_label_set_text(g_lbl_link, buf);
        lv_obj_set_style_text_color(g_lbl_link, colHex(0x10B981), 0);
    } else {
        lv_label_set_text(g_lbl_link, "ESP-NOW ...");
        lv_obj_set_style_text_color(g_lbl_link, colHex(0xF59E0B), 0);
    }
    snprintf(buf, sizeof(buf), "%.1fV  %u°C", st.bus_volts, static_cast<unsigned>(st.max_temp_c));
    lv_label_set_text(g_lbl_telem, buf);

    lv_label_set_text(g_lbl_stop, st.estop ? "ARMER" : "STOP");
    lv_obj_set_style_bg_color(g_btn_stop, colHex(st.estop ? 0xF59E0B : 0xF43F5E), 0);

    // IMU arc & readout
    const float mag = sqrtf(st.roll * st.roll + st.pitch * st.pitch);
    lv_arc_set_value(g_arc_imu, static_cast<int>(constrain(mag, 0.0f, 60.0f)));
    lv_obj_set_style_arc_color(g_arc_imu, colHex(st.hold_imu ? 0x10B981 : 0x38BDF8), LV_PART_INDICATOR);
    lv_label_set_text_fmt(g_lbl_rpy, "R%+d P%+d Y%+d",
                          static_cast<int>(st.roll), static_cast<int>(st.pitch), static_cast<int>(st.yaw));

    lv_label_set_text(g_lbl_hold, st.hold_imu ? "GRIP ACTIF" : "HOLD IMU");
    lv_obj_set_style_bg_color(g_btn_hold, colHex(st.hold_imu ? 0x10B981 : 0x16243A), 0);
    lv_obj_set_style_text_color(g_lbl_hold, colHex(st.hold_imu ? 0x070B12 : 0x38BDF8), 0);
    lv_obj_set_style_border_color(g_btn_hold, colHex(st.hold_imu ? 0x10B981 : 0x38BDF8), 0);

    lv_label_set_text(g_lbl_torque, st.torque_on ? "FIXE" : "LIBRE");
    lv_obj_set_style_bg_color(g_btn_torque, colHex(st.torque_on ? 0x1E293B : 0xF59E0B), 0);
    lv_obj_set_style_text_color(g_lbl_torque, colHex(st.torque_on ? 0x10B981 : 0x070B12), 0);

    // Joint sliders (only update when not actively dragged by finger)
    for (int i = 0; i < 6; ++i) {
        if (!g_slider_dragging[i]) {
            const int v = static_cast<int>(roundf(st.joints[i]));
            lv_slider_set_value(g_sliders[i], v, LV_ANIM_OFF);
            lv_label_set_text_fmt(g_sl_lbls[i], "J%d %+d°", i + 1, v);
        }
    }

    // XYZ readout
    lv_label_set_text_fmt(g_lbl_xyz, "X %+d   Y %+d   Z %+d mm",
                          static_cast<int>(roundf(st.tcp_x)),
                          static_cast<int>(roundf(st.tcp_y)),
                          static_cast<int>(roundf(st.tcp_z)));

    // Sequence bar & play button
    lv_bar_set_value(g_bar_seq, st.wp_count, LV_ANIM_ON);
    if (st.seq_playing) {
        lv_label_set_text_fmt(g_lbl_seq, "LECTURE : POINT %u / %u", st.seq_idx + 1, st.wp_count);
    } else {
        lv_label_set_text_fmt(g_lbl_seq, "SEQUENCE : %u / 12 POINTS", st.wp_count);
    }
    lv_label_set_text(g_lbl_play, st.seq_playing ? "STOP" : "LIRE");
    lv_obj_set_style_bg_color(g_btn_play, colHex(st.seq_playing ? 0xF59E0B : 0x10B981), 0);
}

} // namespace pendant
