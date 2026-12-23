#ifndef LV_CONF_H
#define LV_CONF_H

#include <stdint.h>

#define LV_COLOR_DEPTH 16

/* Memory pool for LVGL objects & animations (96 KB in internal SRAM for max speed) */
#define LV_USE_STDLIB_MALLOC    LV_STDLIB_BUILTIN
#define LV_MEM_SIZE             (96 * 1024U)

/* HAL / Tick */
#define LV_DEF_REFR_PERIOD      16   /* ~60 Hz max refresh */
#define LV_DPI_DEF              130

/* Rendering */
#define LV_DRAW_SW_SUPPORT_RGB565      1
#define LV_DRAW_SW_SUPPORT_RGB565A8    1
#define LV_DRAW_SW_COMPLEX             1
#define LV_SHADOW_CACHE_SIZE           0

/* Anti-aliased Montserrat fonts */
#define LV_FONT_MONTSERRAT_12   1
#define LV_FONT_MONTSERRAT_14   1
#define LV_FONT_MONTSERRAT_16   1
#define LV_FONT_MONTSERRAT_20   1
#define LV_FONT_DEFAULT         &lv_font_montserrat_14

/* Widgets */
#define LV_USE_ARC              1
#define LV_USE_BAR              1
#define LV_USE_BUTTON           1
#define LV_USE_BUTTONMATRIX     1
#define LV_USE_LABEL            1
#define LV_USE_SLIDER           1
#define LV_USE_TABVIEW          1
#define LV_USE_FLEX             1
#define LV_USE_GRID             1

/* Themes & Animations */
#define LV_USE_THEME_DEFAULT    1
#define LV_THEME_DEFAULT_DARK   1
#define LV_THEME_DEFAULT_GROW   1
#define LV_THEME_DEFAULT_TRANSITION_TIME 80

#define LV_USE_LOG              0

#endif /* LV_CONF_H */
