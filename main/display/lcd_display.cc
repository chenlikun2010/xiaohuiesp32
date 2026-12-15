#include "lcd_display.h"
#include "assets/lang_config.h"
#include "settings.h"

#include <vector>
#include <algorithm>
#include <string>
#include <font_awesome.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_lvgl_port.h>
#include <src/misc/lv_text_private.h>
#include <string_view>
#include <esp_psram.h>
#include <cstring>

#include "board.h"

#define TAG "LcdDisplay"

static uint8_t* s_charge_icon_px = nullptr;
static lv_image_dsc_t s_charge_icon_dsc;

// Color definitions for dark theme
#define DARK_BACKGROUND_COLOR       lv_color_hex(0x121212)     // Dark background
#define DARK_TEXT_COLOR             lv_color_white()           // White text
#define DARK_CHAT_BACKGROUND_COLOR  lv_color_hex(0x1E1E1E)     // Slightly lighter than background
#define DARK_USER_BUBBLE_COLOR      lv_color_hex(0x1A6C37)     // Dark green
#define DARK_ASSISTANT_BUBBLE_COLOR lv_color_hex(0x333333)     // Dark gray
#define DARK_SYSTEM_BUBBLE_COLOR    lv_color_hex(0x2A2A2A)     // Medium gray
#define DARK_SYSTEM_TEXT_COLOR      lv_color_hex(0xAAAAAA)     // Light gray text
#define DARK_BORDER_COLOR           lv_color_hex(0x333333)     // Dark gray border
#define DARK_LOW_BATTERY_COLOR      lv_color_hex(0xFF0000)     // Red for dark mode

// Color definitions for light theme
#define LIGHT_BACKGROUND_COLOR       lv_color_white()           // White background
#define LIGHT_TEXT_COLOR             lv_color_black()           // Black text
#define LIGHT_CHAT_BACKGROUND_COLOR  lv_color_hex(0xE0E0E0)     // Light gray background
#define LIGHT_USER_BUBBLE_COLOR      lv_color_hex(0x95EC69)     // WeChat green
#define LIGHT_ASSISTANT_BUBBLE_COLOR lv_color_white()           // White
#define LIGHT_SYSTEM_BUBBLE_COLOR    lv_color_hex(0xE0E0E0)     // Light gray
#define LIGHT_SYSTEM_TEXT_COLOR      lv_color_hex(0x666666)     // Dark gray text
#define LIGHT_BORDER_COLOR           lv_color_hex(0xE0E0E0)     // Light gray border
#define LIGHT_LOW_BATTERY_COLOR      lv_color_black()           // Black for light mode


// Define dark theme colors
const ThemeColors DARK_THEME = {
    .background = DARK_BACKGROUND_COLOR,
    .text = DARK_TEXT_COLOR,
    .chat_background = DARK_CHAT_BACKGROUND_COLOR,
    .user_bubble = DARK_USER_BUBBLE_COLOR,
    .assistant_bubble = DARK_ASSISTANT_BUBBLE_COLOR,
    .system_bubble = DARK_SYSTEM_BUBBLE_COLOR,
    .system_text = DARK_SYSTEM_TEXT_COLOR,
    .border = DARK_BORDER_COLOR,
    .low_battery = DARK_LOW_BATTERY_COLOR
};

// Define light theme colors
const ThemeColors LIGHT_THEME = {
    .background = LIGHT_BACKGROUND_COLOR,
    .text = LIGHT_TEXT_COLOR,
    .chat_background = LIGHT_CHAT_BACKGROUND_COLOR,
    .user_bubble = LIGHT_USER_BUBBLE_COLOR,
    .assistant_bubble = LIGHT_ASSISTANT_BUBBLE_COLOR,
    .system_bubble = LIGHT_SYSTEM_BUBBLE_COLOR,
    .system_text = LIGHT_SYSTEM_TEXT_COLOR,
    .border = LIGHT_BORDER_COLOR,
    .low_battery = LIGHT_LOW_BATTERY_COLOR
};

LV_FONT_DECLARE(font_awesome_30_4);
LV_FONT_DECLARE(xiaohui_ui_date_32);
LV_FONT_DECLARE(xiaohui_ui_time_58);
LV_IMG_DECLARE(ui_image_img_hui);
LV_IMG_DECLARE(xiaocheng);
LV_IMG_DECLARE(xiaocheng_big);
LcdDisplay::LcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, DisplayFonts fonts, int width, int height)
    : panel_io_(panel_io), panel_(panel), fonts_(fonts) {
    width_ = width;
    height_ = height;

    // Load theme from settings
    Settings settings("display", false);
    current_theme_name_ = settings.GetString("theme", "light");

    // Update the theme
    if (current_theme_name_ == "dark") {
        current_theme_ = DARK_THEME;
    } else if (current_theme_name_ == "light") {
        current_theme_ = LIGHT_THEME;
    }
}

SpiLcdDisplay::SpiLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                           int width, int height, int offset_x, int offset_y, bool mirror_x, bool mirror_y, bool swap_xy,
                           DisplayFonts fonts)
    : LcdDisplay(panel_io, panel, fonts, width, height) {

    // draw white
    std::vector<uint16_t> buffer(width_, 0xFFFF);
    for (int y = 0; y < height_; y++) {
        esp_lcd_panel_draw_bitmap(panel_, 0, y, width_, y + 1, buffer.data());
    }

    // Set the display to on
    ESP_LOGI(TAG, "Turning display on");
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

#if CONFIG_SPIRAM
    // lv image cache, currently only PNG is supported
    size_t psram_size_mb = esp_psram_get_size() / 1024 / 1024;
    if (psram_size_mb >= 8) {
        lv_image_cache_resize(2 * 1024 * 1024, true);
        ESP_LOGI(TAG, "Use 2MB of PSRAM for image cache");
    } else if (psram_size_mb >= 2) {
        lv_image_cache_resize(512 * 1024, true);
        ESP_LOGI(TAG, "Use 512KB of PSRAM for image cache");
    }
#endif

    ESP_LOGI(TAG, "Initialize LVGL port");
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_priority = 1;
#if CONFIG_SOC_CPU_CORES_NUM > 1
    port_cfg.task_affinity = 1;
#endif
    lvgl_port_init(&port_cfg);

    ESP_LOGI(TAG, "Adding LCD display");
    const lvgl_port_display_cfg_t display_cfg = {
        .io_handle = panel_io_,
        .panel_handle = panel_,
        .control_handle = nullptr,
        .buffer_size = static_cast<uint32_t>(width_ * 20),
        .double_buffer = false,
        .trans_size = 0,
        .hres = static_cast<uint32_t>(width_),
        .vres = static_cast<uint32_t>(height_),
        .monochrome = false,
        .rotation = {
            .swap_xy = swap_xy,
            .mirror_x = mirror_x,
            .mirror_y = mirror_y,
        },
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .buff_dma = 1,
            .buff_spiram = 0,
            .sw_rotate = 0,
            .swap_bytes = 1,
            .full_refresh = 0,
            .direct_mode = 0,
        },
    };

    display_ = lvgl_port_add_disp(&display_cfg);
    if (display_ == nullptr) {
        ESP_LOGE(TAG, "Failed to add display");
        return;
    }

    if (offset_x != 0 || offset_y != 0) {
        lv_display_set_offset(display_, offset_x, offset_y);
    }

    SetupUI();
}

// RGB LCD实现
RgbLcdDisplay::RgbLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                           int width, int height, int offset_x, int offset_y,
                           bool mirror_x, bool mirror_y, bool swap_xy,
                           DisplayFonts fonts)
    : LcdDisplay(panel_io, panel, fonts, width, height) {

    // draw white
    std::vector<uint16_t> buffer(width_, 0xFFFF);
    for (int y = 0; y < height_; y++) {
        esp_lcd_panel_draw_bitmap(panel_, 0, y, width_, y + 1, buffer.data());
    }

    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

    ESP_LOGI(TAG, "Initialize LVGL port");
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_priority = 1;
#if CONFIG_SOC_CPU_CORES_NUM > 1
    port_cfg.task_affinity = 1;
#endif
    lvgl_port_init(&port_cfg);

    ESP_LOGI(TAG, "Adding LCD display");
    const lvgl_port_display_cfg_t display_cfg = {
        .io_handle = panel_io_,
        .panel_handle = panel_,
        .buffer_size = static_cast<uint32_t>(width_ * 20),
        .double_buffer = true,
        .hres = static_cast<uint32_t>(width_),
        .vres = static_cast<uint32_t>(height_),
        .rotation = {
            .swap_xy = swap_xy,
            .mirror_x = mirror_x,
            .mirror_y = mirror_y,
        },
        .flags = {
            .buff_dma = 1,
            .swap_bytes = 0,
            .full_refresh = 1,
            .direct_mode = 1,
        },
    };

    const lvgl_port_display_rgb_cfg_t rgb_cfg = {
        .flags = {
            .bb_mode = true,
            .avoid_tearing = true,
        }
    };
    
    display_ = lvgl_port_add_disp_rgb(&display_cfg, &rgb_cfg);
    if (display_ == nullptr) {
        ESP_LOGE(TAG, "Failed to add RGB display");
        return;
    }
    
    if (offset_x != 0 || offset_y != 0) {
        lv_display_set_offset(display_, offset_x, offset_y);
    }

    SetupUI();
}

MipiLcdDisplay::MipiLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                            int width, int height,  int offset_x, int offset_y,
                            bool mirror_x, bool mirror_y, bool swap_xy,
                            DisplayFonts fonts)
    : LcdDisplay(panel_io, panel, fonts, width, height) {

    // Set the display to on
    ESP_LOGI(TAG, "Turning display on");
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

    ESP_LOGI(TAG, "Initialize LVGL port");
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_priority = 1;
#if CONFIG_SOC_CPU_CORES_NUM > 1
    port_cfg.task_affinity = 1;
#endif
    lvgl_port_init(&port_cfg);

    ESP_LOGI(TAG, "Adding LCD display");
    const lvgl_port_display_cfg_t disp_cfg = {
            .io_handle = panel_io,
            .panel_handle = panel,
            .control_handle = nullptr,
            .buffer_size = static_cast<uint32_t>(width_ * 50),
            .double_buffer = false,
            .hres = static_cast<uint32_t>(width_),
            .vres = static_cast<uint32_t>(height_),
            .monochrome = false,
            /* Rotation values must be same as used in esp_lcd for initial settings of the screen */
            .rotation = {
            .swap_xy = swap_xy,
            .mirror_x = mirror_x,
            .mirror_y = mirror_y,
        },
        .flags = {
            .buff_dma = true,
            .buff_spiram =false,
            .sw_rotate = false,
        },
    };

    const lvgl_port_display_dsi_cfg_t dpi_cfg = {
        .flags = {
            .avoid_tearing = false,
        }
    };
    display_ = lvgl_port_add_disp_dsi(&disp_cfg, &dpi_cfg);
    if (display_ == nullptr) {
        ESP_LOGE(TAG, "Failed to add display");
        return;
    }

    if (offset_x != 0 || offset_y != 0) {
        lv_display_set_offset(display_, offset_x, offset_y);
    }

    SetupUI();
}

LcdDisplay::~LcdDisplay() {
    if (volume_hide_timer_ != nullptr) {
        esp_timer_stop(volume_hide_timer_);
        esp_timer_delete(volume_hide_timer_);
        volume_hide_timer_ = nullptr;
    }
    if (volume_overlay_ != nullptr) {
        DisplayLockGuard lock(this);
        lv_obj_del(volume_overlay_);
        volume_overlay_ = nullptr;
        volume_icon_ = nullptr;
        volume_bar_ = nullptr;
        volume_value_ = nullptr;
    }
    if (charge_only_overlay_ != nullptr) {
        DisplayLockGuard lock(this);
        lv_obj_del(charge_only_overlay_);
        charge_only_overlay_ = nullptr;
        charge_only_icon_ = nullptr;
        charge_only_percent_ = nullptr;
        charge_only_unit_ = nullptr;
    }
    if (s_charge_icon_px != nullptr) {
        heap_caps_free(s_charge_icon_px);
        s_charge_icon_px = nullptr;
    }
    // 然后再清理 LVGL 对象
    if (content_ != nullptr) {
        lv_obj_del(content_);
    }
    if (status_bar_ != nullptr) {
        lv_obj_del(status_bar_);
    }
    if (side_bar_ != nullptr) {
        lv_obj_del(side_bar_);
    }
    if (container_ != nullptr) {
        lv_obj_del(container_);
    }
    if (display_ != nullptr) {
        lv_display_delete(display_);
    }

    if (panel_ != nullptr) {
        esp_lcd_panel_del(panel_);
    }
    if (panel_io_ != nullptr) {
        esp_lcd_panel_io_del(panel_io_);
    }
}

bool LcdDisplay::Lock(int timeout_ms) {
    return lvgl_port_lock(timeout_ms);
}

void LcdDisplay::Unlock() {
    lvgl_port_unlock();
}

void LcdDisplay::EnsureVolumeOverlay() {
    if (volume_overlay_ != nullptr) {
        return;
    }
    lv_obj_t* layer = lv_layer_top();
    if (layer == nullptr) {
        return;
    }

    const lv_coord_t panel_w = LV_HOR_RES > 36 ? LV_HOR_RES - 36 : LV_HOR_RES;
    volume_overlay_ = lv_obj_create(layer);
    lv_obj_set_size(volume_overlay_, panel_w, 56);
    lv_obj_align(volume_overlay_, LV_ALIGN_BOTTOM_MID, 0, -18);
    lv_obj_set_style_bg_color(volume_overlay_, lv_color_hex(0x101010), 0);
    lv_obj_set_style_bg_opa(volume_overlay_, LV_OPA_80, 0);
    lv_obj_set_style_radius(volume_overlay_, 16, 0);
    lv_obj_set_style_border_width(volume_overlay_, 0, 0);
    lv_obj_set_style_shadow_width(volume_overlay_, 0, 0);
    lv_obj_set_style_pad_left(volume_overlay_, 14, 0);
    lv_obj_set_style_pad_right(volume_overlay_, 14, 0);
    lv_obj_set_style_pad_top(volume_overlay_, 0, 0);
    lv_obj_set_style_pad_bottom(volume_overlay_, 0, 0);
    lv_obj_set_style_pad_column(volume_overlay_, 12, 0);
    lv_obj_set_flex_flow(volume_overlay_, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(volume_overlay_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scrollbar_mode(volume_overlay_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_remove_flag(volume_overlay_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(volume_overlay_, LV_OBJ_FLAG_CLICKABLE);

    volume_icon_ = lv_label_create(volume_overlay_);
    if (fonts_.icon_font != nullptr) {
        lv_obj_set_style_text_font(volume_icon_, fonts_.icon_font, 0);
    }
    lv_obj_set_style_text_color(volume_icon_, lv_color_white(), 0);
    lv_label_set_text(volume_icon_, FONT_AWESOME_VOLUME_HIGH);
    lv_obj_remove_flag(volume_icon_, LV_OBJ_FLAG_CLICKABLE);

    volume_bar_ = lv_bar_create(volume_overlay_);
    lv_obj_set_flex_grow(volume_bar_, 1);
    lv_obj_set_height(volume_bar_, 14);
    lv_bar_set_range(volume_bar_, 0, 100);
    lv_bar_set_value(volume_bar_, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(volume_bar_, lv_color_hex(0x3A3A3A), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(volume_bar_, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(volume_bar_, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_pad_all(volume_bar_, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(volume_bar_, lv_color_white(), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(volume_bar_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_radius(volume_bar_, LV_RADIUS_CIRCLE, LV_PART_INDICATOR);
    lv_obj_remove_flag(volume_bar_, LV_OBJ_FLAG_CLICKABLE);

    volume_value_ = lv_label_create(volume_overlay_);
    if (fonts_.text_font != nullptr) {
        lv_obj_set_style_text_font(volume_value_, fonts_.text_font, 0);
    }
    lv_obj_set_style_text_color(volume_value_, lv_color_white(), 0);
    lv_obj_set_style_text_align(volume_value_, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_width(volume_value_, 42);
    lv_label_set_text(volume_value_, "0");
    lv_obj_remove_flag(volume_value_, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_add_flag(volume_overlay_, LV_OBJ_FLAG_HIDDEN);

    if (volume_hide_timer_ == nullptr) {
        const esp_timer_create_args_t args = {
            .callback = [](void* arg) {
                auto* self = static_cast<LcdDisplay*>(arg);
                if (esp_timer_get_time() < self->volume_osd_until_us_.load()) {
                    return;
                }
                DisplayLockGuard lock(self);
                if (self->volume_overlay_ != nullptr) {
                    lv_obj_add_flag(self->volume_overlay_, LV_OBJ_FLAG_HIDDEN);
                }
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "vol_osd",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&args, &volume_hide_timer_) != ESP_OK) {
            ESP_LOGW(TAG, "volume overlay timer create failed");
            volume_hide_timer_ = nullptr;
        }
    }
}

void LcdDisplay::ShowVolume(int volume) {
    if (volume < 0) {
        volume = 0;
    } else if (volume > 100) {
        volume = 100;
    }

    // 先延长显示时间再停定时器。停定时器会等正在执行的隐藏回调结束，
    // 回调看到新的截止时间就不再把刚画出来的音量条关掉。
    volume_osd_until_us_.store(esp_timer_get_time() + 2000 * 1000);
    if (volume_hide_timer_ != nullptr) {
        esp_timer_stop(volume_hide_timer_);
    }

    {
        DisplayLockGuard lock(this);
        EnsureVolumeOverlay();
        if (volume_overlay_ == nullptr || volume_bar_ == nullptr || volume_value_ == nullptr) {
            return;
        }
        const char* icon = FONT_AWESOME_VOLUME_HIGH;
        if (volume <= 0) {
            icon = FONT_AWESOME_VOLUME_XMARK;
        } else if (volume < 40) {
            icon = FONT_AWESOME_VOLUME_LOW;
        } else if (volume < 70) {
            icon = FONT_AWESOME_VOLUME;
        }
        if (volume_icon_ != nullptr) {
            lv_label_set_text(volume_icon_, icon);
        }
        lv_bar_set_value(volume_bar_, volume, LV_ANIM_OFF);
        lv_label_set_text_fmt(volume_value_, "%d", volume);
        lv_obj_remove_flag(volume_overlay_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(volume_overlay_);
        lv_obj_invalidate(volume_overlay_);
        // 屏幕平时靠主循环每秒刷一次。这里直接画到面板上，音量条才跟得上这次按键。
        if (display_ != nullptr) {
            lv_refr_now(display_);
        }
    }

    if (volume_hide_timer_ != nullptr) {
        esp_timer_stop(volume_hide_timer_);
        esp_timer_start_once(volume_hide_timer_, 2000 * 1000);
    }
}

static int ChargeIconSample(const uint8_t* src, uint32_t stride, int w, int h, int x, int y) {
    if (x < 0 || y < 0 || x >= w || y >= h) {
        return 0;
    }
    return src[(uint32_t)y * stride + (uint32_t)x];
}

/** 把 30px 抗锯齿字形双线性放大到约 2 倍，边缘是灰阶过渡，不再是台阶。 */
static bool BuildSmoothChargeIcon(lv_image_dsc_t* dsc, uint8_t** pixels) {
    lv_font_glyph_dsc_t glyph;
    if (!lv_font_get_glyph_dsc(&font_awesome_30_4, &glyph, 0xF376, 0) || glyph.box_w == 0 || glyph.box_h == 0) {
        return false;
    }

    lv_draw_buf_t* src = lv_draw_buf_create(glyph.box_w, glyph.box_h, LV_COLOR_FORMAT_A8, LV_STRIDE_AUTO);
    if (src == nullptr) {
        return false;
    }
    src->header.h = glyph.box_h;
    if (lv_font_get_glyph_bitmap(&glyph, src) == nullptr) {
        lv_font_glyph_release_draw_data(&glyph);
        lv_draw_buf_destroy(src);
        return false;
    }

    const int sw = (int)glyph.box_w;
    const int sh = (int)glyph.box_h;
    const uint32_t src_stride = lv_draw_buf_width_to_stride((uint32_t)sw, LV_COLOR_FORMAT_A8);
    const uint8_t* src_px = src->data;
    constexpr int kScale = 2;
    const int dw = sw * kScale;
    const int dh = sh * kScale;
    const uint32_t dst_stride = lv_draw_buf_width_to_stride((uint32_t)dw, LV_COLOR_FORMAT_A8);
    uint8_t* dst = static_cast<uint8_t*>(heap_caps_malloc(dst_stride * (uint32_t)dh, MALLOC_CAP_8BIT));
    if (dst == nullptr) {
        lv_font_glyph_release_draw_data(&glyph);
        lv_draw_buf_destroy(src);
        return false;
    }

    auto floor_to_int = [](float v) {
        const int i = (int)v;
        return ((float)i > v) ? i - 1 : i;
    };
    for (int y = 0; y < dh; ++y) {
        const float sy = (y + 0.5f) * sh / (float)dh - 0.5f;
        const int y0 = floor_to_int(sy);
        const int y1 = y0 + 1;
        const float fy = sy - (float)y0;
        uint8_t* row = dst + (uint32_t)y * dst_stride;
        for (int x = 0; x < dw; ++x) {
            const float sx = (x + 0.5f) * sw / (float)dw - 0.5f;
            const int x0 = floor_to_int(sx);
            const int x1 = x0 + 1;
            const float fx = sx - (float)x0;
            const float v00 = ChargeIconSample(src_px, src_stride, sw, sh, x0, y0);
            const float v10 = ChargeIconSample(src_px, src_stride, sw, sh, x1, y0);
            const float v01 = ChargeIconSample(src_px, src_stride, sw, sh, x0, y1);
            const float v11 = ChargeIconSample(src_px, src_stride, sw, sh, x1, y1);
            const float top = v00 + (v10 - v00) * fx;
            const float bot = v01 + (v11 - v01) * fx;
            int value = (int)(top + (bot - top) * fy + 0.5f);
            if (value < 0) {
                value = 0;
            } else if (value > 255) {
                value = 255;
            }
            row[x] = (uint8_t)value;
        }
    }

    lv_font_glyph_release_draw_data(&glyph);
    lv_draw_buf_destroy(src);

    lv_memzero(dsc, sizeof(*dsc));
    dsc->header.magic = LV_IMAGE_HEADER_MAGIC;
    dsc->header.cf = LV_COLOR_FORMAT_A8;
    dsc->header.w = (uint32_t)dw;
    dsc->header.h = (uint32_t)dh;
    dsc->header.stride = dst_stride;
    dsc->data_size = dst_stride * (uint32_t)dh;
    dsc->data = dst;
    *pixels = dst;
    return true;
}

void LcdDisplay::EnsureChargeOnlyOverlay() {
    if (charge_only_overlay_ != nullptr) {
        return;
    }
    lv_obj_t* layer = lv_layer_top();
    if (layer == nullptr) {
        return;
    }

    charge_only_overlay_ = lv_obj_create(layer);
    lv_obj_set_size(charge_only_overlay_, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(charge_only_overlay_, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(charge_only_overlay_, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(charge_only_overlay_, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(charge_only_overlay_, 0, 0);
    lv_obj_set_style_border_width(charge_only_overlay_, 0, 0);
    lv_obj_set_style_pad_all(charge_only_overlay_, 0, 0);
    lv_obj_set_style_pad_row(charge_only_overlay_, 18, 0);
    lv_obj_set_flex_flow(charge_only_overlay_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(charge_only_overlay_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(charge_only_overlay_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(charge_only_overlay_, LV_OBJ_FLAG_CLICKABLE);

    if (s_charge_icon_px == nullptr &&
        BuildSmoothChargeIcon(&s_charge_icon_dsc, &s_charge_icon_px)) {
        charge_only_icon_ = lv_image_create(charge_only_overlay_);
        lv_image_set_src(charge_only_icon_, &s_charge_icon_dsc);
        lv_obj_set_style_image_recolor(charge_only_icon_, lv_color_white(), 0);
        lv_obj_set_style_image_recolor_opa(charge_only_icon_, LV_OPA_COVER, 0);
    } else {
        charge_only_icon_ = lv_label_create(charge_only_overlay_);
        lv_obj_set_style_text_font(charge_only_icon_, &font_awesome_30_4, 0);
        lv_obj_set_style_text_color(charge_only_icon_, lv_color_white(), 0);
        lv_label_set_text(charge_only_icon_, FONT_AWESOME_BATTERY_BOLT);
    }
    lv_obj_remove_flag(charge_only_icon_, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t* percent_row = lv_obj_create(charge_only_overlay_);
    lv_obj_set_size(percent_row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(percent_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(percent_row, 0, 0);
    lv_obj_set_style_pad_all(percent_row, 0, 0);
    lv_obj_set_style_pad_column(percent_row, 4, 0);
    lv_obj_set_flex_flow(percent_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(percent_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(percent_row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(percent_row, LV_OBJ_FLAG_CLICKABLE);

    charge_only_percent_ = lv_label_create(percent_row);
    lv_obj_set_style_text_font(charge_only_percent_, &xiaohui_ui_time_58, 0);
    lv_obj_set_style_text_color(charge_only_percent_, lv_color_white(), 0);
    lv_label_set_text(charge_only_percent_, "0");
    lv_obj_remove_flag(charge_only_percent_, LV_OBJ_FLAG_CLICKABLE);

    charge_only_unit_ = lv_label_create(percent_row);
    if (fonts_.text_font != nullptr) {
        lv_obj_set_style_text_font(charge_only_unit_, fonts_.text_font, 0);
    }
    lv_obj_set_style_text_color(charge_only_unit_, lv_color_white(), 0);
    lv_label_set_text(charge_only_unit_, "%");
    lv_obj_remove_flag(charge_only_unit_, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_add_flag(charge_only_overlay_, LV_OBJ_FLAG_HIDDEN);
}

void LcdDisplay::ShowChargeOnly(int percent) {
    if (percent < 0) {
        percent = 0;
    } else if (percent > 100) {
        percent = 100;
    }

    DisplayLockGuard lock(this);
    EnsureChargeOnlyOverlay();
    if (charge_only_overlay_ == nullptr || charge_only_percent_ == nullptr) {
        return;
    }
    lv_label_set_text_fmt(charge_only_percent_, "%d", percent);
    lv_obj_remove_flag(charge_only_overlay_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(charge_only_overlay_);
    if (display_ != nullptr) {
        lv_refr_now(display_);
    }
}

void LcdDisplay::HideChargeOnly() {
    DisplayLockGuard lock(this);
    if (charge_only_overlay_ == nullptr) {
        return;
    }
    lv_obj_add_flag(charge_only_overlay_, LV_OBJ_FLAG_HIDDEN);
    if (display_ != nullptr) {
        lv_refr_now(display_);
    }
}

void LcdDisplay::CreateTimeScreen() {
    DisplayLockGuard lock(this);
    
    // Create time screen
    time_screen_ = lv_obj_create(lv_screen_active());
    lv_obj_set_size(time_screen_, LV_HOR_RES, LV_VER_RES);
    // lv_obj_set_style_bg_color(time_screen_,lv_color_make(0, 120, 215), 0);
    // 渐变色背景：Windows 浓色主题蓝（上深 → 下浅）
    lv_obj_set_style_bg_color(time_screen_, lv_color_make(0, 80, 155), 0);    // 顶部深色
    // lv_obj_set_style_bg_grad_color(time_screen_, lv_color_make(0, 140, 235), 0); // 底部亮色
    // lv_obj_set_style_bg_grad_dir(time_screen_, LV_GRAD_DIR_VER, 0);           // 垂直渐变
    
    lv_obj_set_flex_flow(time_screen_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(time_screen_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    //替换背景。。。。。。。。。。。。。。。。。。。。。。。。。。。。    
    lv_obj_set_style_border_width(time_screen_, 0, 0);
    // 只去掉轮廓
    lv_obj_set_style_outline_width(time_screen_, 0, 0);
    lv_obj_set_style_radius(time_screen_, 0, 0);
        
    // Create time label
    time_label_ = lv_label_create(time_screen_);
    lv_obj_set_style_text_font(time_label_, fonts_.text_font, 0);
    lv_obj_set_style_text_color(time_label_, lv_color_white(), 0);
    lv_obj_set_style_text_font(time_label_, &xiaohui_ui_time_58, 0); // Use appropriate font size for time
    lv_label_set_text(time_label_, "00:00:00");
    
    // Create date label
    date_label_ = lv_label_create(time_screen_);
    lv_obj_set_style_text_font(date_label_, fonts_.text_font, 0);
    lv_obj_set_style_text_color(date_label_, lv_color_white(), 0);
    lv_obj_set_style_text_font(date_label_, &xiaohui_ui_date_32, 0);
    //lv_label_set_text(date_label_, "01月01日 周日");
    
    // Set spacing between elements
    lv_obj_set_style_pad_row(time_screen_, 10, 0);
    
    // Hide time screen by default
    lv_obj_add_flag(time_screen_, LV_OBJ_FLAG_HIDDEN);
}

void LcdDisplay::ShowTimeScreen() {
    DisplayLockGuard lock(this);
    
    // Check if time screen is created, if not create it
    if (time_screen_ == nullptr) {
        CreateTimeScreen();
    }
    
    // Update time display to show current time
    UpdateTimeDisplay();
    
    // Hide other screens or UI elements if necessary
    if (container_ != nullptr) {
        lv_obj_add_flag(container_, LV_OBJ_FLAG_HIDDEN);
    }
    
    // Show time screen
    lv_obj_remove_flag(time_screen_, LV_OBJ_FLAG_HIDDEN);
}

void LcdDisplay::HideTimeScreen() {
    DisplayLockGuard lock(this);
    
    // Hide time screen if it exists
    if (time_screen_ != nullptr) {
        lv_obj_add_flag(time_screen_, LV_OBJ_FLAG_HIDDEN);
    }
    
    // Show other screens or UI elements if necessary
    if (container_ != nullptr) {
        lv_obj_remove_flag(container_, LV_OBJ_FLAG_HIDDEN);
    }
}

void LcdDisplay::UpdateTimeDisplay() {
    // The caller owns the LVGL display lock.
    
    // Check if time screen is created
    if (time_screen_ == nullptr) {
        CreateTimeScreen();
    }
    
    // Get current time
    time_t now = time(NULL);
    struct tm* tm = localtime(&now);
    
    // Update time label with seconds
    if (time_label_ != nullptr) {
        char time_str[16];
        strftime(time_str, sizeof(time_str), "%H:%M:%S", tm);
        if (strcmp(lv_label_get_text(time_label_), time_str) != 0) {
            lv_label_set_text(time_label_, time_str);
        }
    }
    
    // Update date label with Chinese format and week day
    if (date_label_ != nullptr) {
        char date_str[32];
        
        // Get Chinese week day
        const char* week_days[] = {"周日", "周一", "周二", "周三", "周四", "周五", "周六"};
        const char* week_day = week_days[tm->tm_wday];
        
        // Format date as MM月DD日 周X
        snprintf(date_str, sizeof(date_str), "%02d月%02d日 %s", 
                 tm->tm_mon + 1, tm->tm_mday, week_day);
        
        if (strcmp(lv_label_get_text(date_label_), date_str) != 0) {
            lv_label_set_text(date_label_, date_str);
        }
    }
}

void LcdDisplay::RefreshTimeScreenNow() {
    DisplayLockGuard lock(this);
    if (time_screen_ == nullptr || lv_obj_has_flag(time_screen_, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    UpdateTimeDisplay();
    lv_refr_now(display_);
}

void LcdDisplay::UpdateStatusBar(bool update_all) {
    // Call parent class's UpdateStatusBar function
    Display::UpdateStatusBar(update_all);
    
    DisplayLockGuard lock(this);
    if (time_screen_ && !lv_obj_has_flag(time_screen_, LV_OBJ_FLAG_HIDDEN)) {
        UpdateTimeDisplay();
    }
}

void LcdDisplay::SetPowerSaveMode(bool on) {
    Display::SetPowerSaveMode(on);
    if (panel_ != nullptr) {
        esp_err_t err = esp_lcd_panel_disp_on_off(panel_, !on);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to set LCD display %s: %s",
                     on ? "off" : "on", esp_err_to_name(err));
        }
    }
}

#if CONFIG_USE_WECHAT_MESSAGE_STYLE
void LcdDisplay::SetupUI() {
    DisplayLockGuard lock(this);

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, fonts_.text_font, 0);
    lv_obj_set_style_text_color(screen, current_theme_.text, 0);
    lv_obj_set_style_bg_color(screen, current_theme_.background, 0);

    /* Container */
    container_ = lv_obj_create(screen);
    lv_obj_set_size(container_, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_flex_flow(container_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(container_, 0, 0);
    lv_obj_set_style_border_width(container_, 0, 0);
    lv_obj_set_style_pad_row(container_, 0, 0);
    lv_obj_set_style_bg_color(container_, current_theme_.background, 0);
    lv_obj_set_style_border_color(container_, current_theme_.border, 0);
    lv_obj_set_style_radius(container_, 0, 0);  // 添加这一行

    /* Status bar */
    status_bar_ = lv_obj_create(container_);
    lv_obj_set_size(status_bar_, LV_HOR_RES, LV_SIZE_CONTENT);
    lv_obj_set_style_radius(status_bar_, 0, 0);
    lv_obj_set_style_bg_color(status_bar_, current_theme_.background, 0);
    lv_obj_set_style_text_color(status_bar_, current_theme_.text, 0);
    
    /* Content - Chat area */
    content_ = lv_obj_create(container_);
    lv_obj_set_style_radius(content_, 0, 0);
    lv_obj_set_width(content_, LV_HOR_RES);
    lv_obj_set_flex_grow(content_, 1);
    lv_obj_set_style_pad_all(content_, 10, 0);
    lv_obj_set_style_bg_color(content_, current_theme_.chat_background, 0); // Background for chat area
    lv_obj_set_style_border_color(content_, current_theme_.border, 0); // Border color for chat area

    // Enable scrolling for chat content
    lv_obj_set_scrollbar_mode(content_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scroll_dir(content_, LV_DIR_VER);
    
    // Create a flex container for chat messages
    lv_obj_set_flex_flow(content_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(content_, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_set_style_pad_row(content_, 10, 0); // Space between messages

    // We'll create chat messages dynamically in SetChatMessage
    chat_message_label_ = nullptr;

    /* Status bar */
    lv_obj_set_flex_flow(status_bar_, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(status_bar_, 0, 0);
    lv_obj_set_style_border_width(status_bar_, 0, 0);
    lv_obj_set_style_pad_column(status_bar_, 0, 0);
    lv_obj_set_style_pad_left(status_bar_, 10, 0);
    lv_obj_set_style_pad_right(status_bar_, 10, 0);
    lv_obj_set_style_pad_top(status_bar_, 2, 0);
    lv_obj_set_style_pad_bottom(status_bar_, 2, 0);
    lv_obj_set_scrollbar_mode(status_bar_, LV_SCROLLBAR_MODE_OFF);
    // 设置状态栏的内容垂直居中
    lv_obj_set_flex_align(status_bar_, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    // 创建emotion_label_在状态栏最左侧
    emotion_label_ = lv_label_create(status_bar_);
    lv_obj_set_style_text_font(emotion_label_, &font_awesome_30_4, 0);
    lv_obj_set_style_text_color(emotion_label_, current_theme_.text, 0);
    lv_label_set_text(emotion_label_, FONT_AWESOME_MICROCHIP_AI);
    lv_obj_set_style_margin_right(emotion_label_, 5, 0); // 添加右边距，与后面的元素分隔

    notification_label_ = lv_label_create(status_bar_);
    lv_obj_set_flex_grow(notification_label_, 1);
    lv_obj_set_style_text_align(notification_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(notification_label_, current_theme_.text, 0);
    lv_label_set_text(notification_label_, "");
    lv_obj_add_flag(notification_label_, LV_OBJ_FLAG_HIDDEN);

    status_label_ = lv_label_create(status_bar_);
    lv_obj_set_flex_grow(status_label_, 1);
    lv_label_set_long_mode(status_label_, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(status_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(status_label_, current_theme_.text, 0);
    lv_label_set_text(status_label_, Lang::Strings::INITIALIZING);
    
    mute_label_ = lv_label_create(status_bar_);
    lv_label_set_text(mute_label_, "");
    lv_obj_set_style_text_font(mute_label_, fonts_.icon_font, 0);
    lv_obj_set_style_text_color(mute_label_, current_theme_.text, 0);

    network_label_ = lv_label_create(status_bar_);
    lv_label_set_text(network_label_, "");
    lv_obj_set_style_text_font(network_label_, fonts_.icon_font, 0);
    lv_obj_set_style_text_color(network_label_, current_theme_.text, 0);
    lv_obj_set_style_margin_left(network_label_, 5, 0); // 添加左边距，与前面的元素分隔

    battery_label_ = lv_label_create(status_bar_);
    lv_label_set_text(battery_label_, "");
    lv_obj_set_style_text_font(battery_label_, fonts_.icon_font, 0);
    lv_obj_set_style_text_color(battery_label_, current_theme_.text, 0);
    lv_obj_set_style_margin_left(battery_label_, 5, 0); // 添加左边距，与前面的元素分隔

    // 创建电池百分比文字标签
    battery_percent_label_ = lv_label_create(status_bar_);
    lv_label_set_text(battery_percent_label_, "---%");  // 初始占位文本，确保flex布局分配空间
    lv_obj_set_style_text_font(battery_percent_label_, fonts_.text_font, 0);
    lv_obj_set_style_text_color(battery_percent_label_, current_theme_.text, 0);
    lv_obj_set_style_margin_left(battery_percent_label_, 2, 0); // 与图标稍分隔

    low_battery_popup_ = lv_obj_create(screen);
    lv_obj_set_scrollbar_mode(low_battery_popup_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_size(low_battery_popup_, LV_HOR_RES * 0.9, fonts_.text_font->line_height * 2);
    lv_obj_align(low_battery_popup_, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(low_battery_popup_, current_theme_.low_battery, 0);
    lv_obj_set_style_radius(low_battery_popup_, 10, 0);
    low_battery_label_ = lv_label_create(low_battery_popup_);
    lv_label_set_text(low_battery_label_, Lang::Strings::BATTERY_NEED_CHARGE);
    lv_obj_set_style_text_color(low_battery_label_, lv_color_white(), 0);
    lv_obj_center(low_battery_label_);
    lv_obj_add_flag(low_battery_popup_, LV_OBJ_FLAG_HIDDEN);
    
    // Initialize time screen
    CreateTimeScreen();
}
#if CONFIG_IDF_TARGET_ESP32P4
#define  MAX_MESSAGES 40
#else
#define  MAX_MESSAGES 20
#endif
void LcdDisplay::SetChatMessage(const char* role, const char* content) {
    DisplayLockGuard lock(this);
    if (content_ == nullptr) {
        return;
    }
    
    //避免出现空的消息框
    if(strlen(content) == 0) return;
    
    // 检查消息数量是否超过限制
    uint32_t child_count = lv_obj_get_child_cnt(content_);
    if (child_count >= MAX_MESSAGES) {
        // 删除最早的消息（第一个子对象）
        lv_obj_t* first_child = lv_obj_get_child(content_, 0);
        lv_obj_t* last_child = lv_obj_get_child(content_, child_count - 1);
        if (first_child != nullptr) {
            lv_obj_del(first_child);
        }
        // Scroll to the last message immediately
        if (last_child != nullptr) {
            lv_obj_scroll_to_view_recursive(last_child, LV_ANIM_OFF);
        }
    }
    
    // 折叠系统消息（如果是系统消息，检查最后一个消息是否也是系统消息）
    if (strcmp(role, "system") == 0 && child_count > 0) {
        // 获取最后一个消息容器
        lv_obj_t* last_container = lv_obj_get_child(content_, child_count - 1);
        if (last_container != nullptr && lv_obj_get_child_cnt(last_container) > 0) {
            // 获取容器内的气泡
            lv_obj_t* last_bubble = lv_obj_get_child(last_container, 0);
            if (last_bubble != nullptr) {
                // 检查气泡类型是否为系统消息
                void* bubble_type_ptr = lv_obj_get_user_data(last_bubble);
                if (bubble_type_ptr != nullptr && strcmp((const char*)bubble_type_ptr, "system") == 0) {
                    // 如果最后一个消息也是系统消息，则删除它
                    lv_obj_del(last_container);
                }
            }
        }
    }
    
    // Create a message bubble
    lv_obj_t* msg_bubble = lv_obj_create(content_);
    lv_obj_set_style_radius(msg_bubble, 8, 0);
    lv_obj_set_scrollbar_mode(msg_bubble, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_border_width(msg_bubble, 1, 0);
    lv_obj_set_style_border_color(msg_bubble, current_theme_.border, 0);
    lv_obj_set_style_pad_all(msg_bubble, 8, 0);

    // Create the message text
    lv_obj_t* msg_text = lv_label_create(msg_bubble);
    lv_label_set_text(msg_text, content);
    
    // 计算文本实际宽度
    lv_coord_t text_width = lv_txt_get_width(content, strlen(content), fonts_.text_font, 0);

    // 计算气泡宽度
    lv_coord_t max_width = LV_HOR_RES * 85 / 100 - 16;  // 屏幕宽度的85%
    lv_coord_t min_width = 20;  
    lv_coord_t bubble_width;
    
    // 确保文本宽度不小于最小宽度
    if (text_width < min_width) {
        text_width = min_width;
    }

    // 如果文本宽度小于最大宽度，使用文本宽度
    if (text_width < max_width) {
        bubble_width = text_width; 
    } else {
        bubble_width = max_width;
    }
    
    // 设置消息文本的宽度
    lv_obj_set_width(msg_text, bubble_width);  // 减去padding
    lv_label_set_long_mode(msg_text, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg_text, fonts_.text_font, 0);

    // 设置气泡宽度
    lv_obj_set_width(msg_bubble, bubble_width);
    lv_obj_set_height(msg_bubble, LV_SIZE_CONTENT);

    // Set alignment and style based on message role
    if (strcmp(role, "user") == 0) {
        // User messages are right-aligned with green background
        lv_obj_set_style_bg_color(msg_bubble, current_theme_.user_bubble, 0);
        // Set text color for contrast
        lv_obj_set_style_text_color(msg_text, current_theme_.text, 0);
        
        // 设置自定义属性标记气泡类型
        lv_obj_set_user_data(msg_bubble, (void*)"user");
        
        // Set appropriate width for content
        lv_obj_set_width(msg_bubble, LV_SIZE_CONTENT);
        lv_obj_set_height(msg_bubble, LV_SIZE_CONTENT);
        
        // Don't grow
        lv_obj_set_style_flex_grow(msg_bubble, 0, 0);
    } else if (strcmp(role, "assistant") == 0) {
        // Assistant messages are left-aligned with white background
        lv_obj_set_style_bg_color(msg_bubble, current_theme_.assistant_bubble, 0);
        // Set text color for contrast
        lv_obj_set_style_text_color(msg_text, current_theme_.text, 0);
        
        // 设置自定义属性标记气泡类型
        lv_obj_set_user_data(msg_bubble, (void*)"assistant");
        
        // Set appropriate width for content
        lv_obj_set_width(msg_bubble, LV_SIZE_CONTENT);
        lv_obj_set_height(msg_bubble, LV_SIZE_CONTENT);
        
        // Don't grow
        lv_obj_set_style_flex_grow(msg_bubble, 0, 0);
    } else if (strcmp(role, "system") == 0) {
        // System messages are center-aligned with light gray background
        lv_obj_set_style_bg_color(msg_bubble, current_theme_.system_bubble, 0);
        // Set text color for contrast
        lv_obj_set_style_text_color(msg_text, current_theme_.system_text, 0);
        
        // 设置自定义属性标记气泡类型
        lv_obj_set_user_data(msg_bubble, (void*)"system");
        
        // Set appropriate width for content
        lv_obj_set_width(msg_bubble, LV_SIZE_CONTENT);
        lv_obj_set_height(msg_bubble, LV_SIZE_CONTENT);
        
        // Don't grow
        lv_obj_set_style_flex_grow(msg_bubble, 0, 0);
    }
    
    // Create a full-width container for user messages to ensure right alignment
    if (strcmp(role, "user") == 0) {
        // Create a full-width container
        lv_obj_t* container = lv_obj_create(content_);
        lv_obj_set_width(container, LV_HOR_RES);
        lv_obj_set_height(container, LV_SIZE_CONTENT);
        
        // Make container transparent and borderless
        lv_obj_set_style_bg_opa(container, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(container, 0, 0);
        lv_obj_set_style_pad_all(container, 0, 0);
        
        // Move the message bubble into this container
        lv_obj_set_parent(msg_bubble, container);
        
        // Right align the bubble in the container
        lv_obj_align(msg_bubble, LV_ALIGN_RIGHT_MID, -25, 0);
        
        // Auto-scroll to this container
        lv_obj_scroll_to_view_recursive(container, LV_ANIM_ON);
    } else if (strcmp(role, "system") == 0) {
        // 为系统消息创建全宽容器以确保居中对齐
        lv_obj_t* container = lv_obj_create(content_);
        lv_obj_set_width(container, LV_HOR_RES);
        lv_obj_set_height(container, LV_SIZE_CONTENT);
        
        // 使容器透明且无边框
        lv_obj_set_style_bg_opa(container, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(container, 0, 0);
        lv_obj_set_style_pad_all(container, 0, 0);
        
        // 将消息气泡移入此容器
        lv_obj_set_parent(msg_bubble, container);
        
        // 将气泡居中对齐在容器中
        lv_obj_align(msg_bubble, LV_ALIGN_CENTER, 0, 0);
        
        // 自动滚动底部
        lv_obj_scroll_to_view_recursive(container, LV_ANIM_ON);
    } else {
        // For assistant messages
        // Left align assistant messages
        lv_obj_align(msg_bubble, LV_ALIGN_LEFT_MID, 0, 0);

        // Auto-scroll to the message bubble
        lv_obj_scroll_to_view_recursive(msg_bubble, LV_ANIM_ON);
    }
    
    // Store reference to the latest message label
    chat_message_label_ = msg_text;
}

void LcdDisplay::SetPreviewImage(const lv_img_dsc_t* img_dsc) {
    DisplayLockGuard lock(this);
    if (display_ == nullptr) {
        return;
    }
    
    if (img_dsc != nullptr) {
        // Get the active screen
        lv_obj_t* screen = lv_screen_active();
        
        // 隐藏其他UI元素，全屏显示摄像头
        if (status_bar_ != nullptr) {
            lv_obj_add_flag(status_bar_, LV_OBJ_FLAG_HIDDEN);
        }
        if (input_bar_ != nullptr) {
            lv_obj_add_flag(input_bar_, LV_OBJ_FLAG_HIDDEN);
        }
        if (content_ != nullptr) {
            lv_obj_add_flag(content_, LV_OBJ_FLAG_HIDDEN);
        }
        
        // Create image object directly on screen
        lv_obj_t* preview_image = lv_image_create(screen);
        
        // Copy the image descriptor and data to avoid source data changes
        lv_img_dsc_t* copied_img_dsc = (lv_img_dsc_t*)heap_caps_malloc(sizeof(lv_img_dsc_t), MALLOC_CAP_8BIT);
        if (copied_img_dsc == nullptr) {
            ESP_LOGE(TAG, "Failed to allocate memory for image descriptor");
            lv_obj_del(preview_image);
            return;
        }
        
        // Copy the header
        copied_img_dsc->header = img_dsc->header;
        copied_img_dsc->data_size = img_dsc->data_size;
        
        // Copy the image data
        uint8_t* copied_data = (uint8_t*)heap_caps_malloc(img_dsc->data_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (copied_data == nullptr) {
            // Fallback to internal RAM if SPIRAM allocation fails
            copied_data = (uint8_t*)heap_caps_malloc(img_dsc->data_size, MALLOC_CAP_8BIT);
        }
        if (copied_data == nullptr) {
            ESP_LOGE(TAG, "Failed to allocate memory for image data (size: %lu bytes)", img_dsc->data_size);
            heap_caps_free(copied_img_dsc);
            lv_obj_del(preview_image);
            return;
        }
        
        memcpy(copied_data, img_dsc->data, img_dsc->data_size);
        copied_img_dsc->data = copied_data;
        
        // Set image to fill the entire screen
        lv_coord_t img_width = copied_img_dsc->header.w;
        lv_coord_t img_height = copied_img_dsc->header.h;
        
        // Calculate zoom to fill screen while maintaining aspect ratio
        lv_coord_t zoom_w = (LV_HOR_RES * 256) / img_width;
        lv_coord_t zoom_h = (LV_VER_RES * 256) / img_height;
        lv_coord_t zoom = (zoom_w < zoom_h) ? zoom_w : zoom_h;
        
        // If image is smaller than screen, allow upscaling
        // If larger, always fit within screen (no more than 256 = 100%)
        if (zoom > 256) zoom = 256;
        
        // Set image properties
        lv_image_set_antialias(preview_image, false);
        lv_image_set_src(preview_image, copied_img_dsc);
        lv_image_set_scale(preview_image, zoom);
        lv_obj_set_size(preview_image, LV_HOR_RES, LV_VER_RES);
        lv_obj_align(preview_image, LV_ALIGN_CENTER, 0, 0);
        
        // Add event handler to clean up copied data when image is deleted
        lv_obj_add_event_cb(preview_image, [](lv_event_t* e) {
            lv_img_dsc_t* copied_img_dsc = (lv_img_dsc_t*)lv_event_get_user_data(e);
            if (copied_img_dsc != nullptr) {
                heap_caps_free((void*)copied_img_dsc->data);
                heap_caps_free(copied_img_dsc);
            }
        }, LV_EVENT_DELETE, (void*)copied_img_dsc);
    }
}
#else
void LcdDisplay::SetupUI() {
    DisplayLockGuard lock(this);

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, fonts_.text_font, 0);
    lv_obj_set_style_text_color(screen, current_theme_.text, 0);
    lv_obj_set_style_bg_color(screen, current_theme_.background, 0);

    /* Container */
    container_ = lv_obj_create(screen);
    lv_obj_set_size(container_, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_flex_flow(container_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(container_, 0, 0);
    lv_obj_set_style_border_width(container_, 0, 0);
    lv_obj_set_style_pad_row(container_, 0, 0);
    lv_obj_set_style_bg_color(container_, current_theme_.background, 0);
    lv_obj_set_style_border_color(container_, current_theme_.border, 0);
    lv_obj_set_style_radius(container_, 0, 0);  // 添加这一行
    /* Status bar */
    status_bar_ = lv_obj_create(container_);
    lv_obj_set_size(status_bar_, LV_HOR_RES, fonts_.text_font->line_height);
    lv_obj_set_style_radius(status_bar_, 0, 0);
    lv_obj_set_style_bg_color(status_bar_, current_theme_.background, 0);
    lv_obj_set_style_text_color(status_bar_, current_theme_.text, 0);
    
    /* Content */
    content_ = lv_obj_create(container_);
    lv_obj_set_scrollbar_mode(content_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_radius(content_, 0, 0);
    lv_obj_set_width(content_, LV_HOR_RES);
    lv_obj_set_flex_grow(content_, 1);
    lv_obj_set_style_pad_all(content_, 5, 0);
    lv_obj_set_style_bg_color(content_, current_theme_.chat_background, 0);
    lv_obj_set_style_border_width(content_, 0, 0);
    lv_obj_set_style_border_color(content_, current_theme_.border, 0);

    lv_obj_set_flex_flow(content_, LV_FLEX_FLOW_COLUMN); // 垂直布局（从上到下）
    lv_obj_set_flex_align(content_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_SPACE_EVENLY);

    preview_image_ = lv_image_create(content_);
    lv_obj_set_size(preview_image_, width_ * 0.8, height_ * 0.45);
    lv_image_set_src(preview_image_, &ui_image_img_hui);

    // 用原来一行字幕的占位把开机图摆到最初的位置，然后立刻拿掉。
    // 之后字幕不再参与布局，改字不会再推动开机图。
    const int caption_line_h = fonts_.text_font != nullptr && fonts_.text_font->line_height > 0
        ? fonts_.text_font->line_height
        : 25;
    lv_obj_t* logo_footprint = lv_obj_create(content_);
    lv_obj_set_size(logo_footprint, LV_HOR_RES * 0.9, caption_line_h);
    lv_obj_set_style_bg_opa(logo_footprint, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(logo_footprint, 0, 0);
    lv_obj_set_style_pad_all(logo_footprint, 0, 0);
    lv_obj_update_layout(content_);

    lv_area_t content_area;
    lv_area_t logo_area;
    lv_obj_get_content_coords(content_, &content_area);
    lv_obj_get_coords(preview_image_, &logo_area);
    lv_obj_delete(logo_footprint);

    lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_IGNORE_LAYOUT);
    logo_pos_x_ = logo_area.x1 - content_area.x1;
    logo_pos_y_ = logo_area.y1 - content_area.y1;
    lv_obj_set_pos(preview_image_, logo_pos_x_, logo_pos_y_);

    chat_message_label_ = lv_label_create(content_);
    lv_obj_add_flag(chat_message_label_, LV_OBJ_FLAG_FLOATING);
    lv_obj_add_flag(chat_message_label_, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_remove_flag(chat_message_label_, LV_OBJ_FLAG_CLICKABLE);
    lv_label_set_text(chat_message_label_, "");
    lv_obj_set_scrollbar_mode(chat_message_label_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_pad_top(chat_message_label_, 0, 0);
    lv_obj_set_style_pad_bottom(chat_message_label_, 0, 0);
    lv_label_set_recolor(chat_message_label_, false);
    lv_obj_set_width(chat_message_label_, LV_HOR_RES * 0.9);
    lv_obj_set_height(chat_message_label_, caption_line_h * 4);
    lv_label_set_long_mode(chat_message_label_, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(chat_message_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(chat_message_label_, current_theme_.text, 0);
    lv_obj_align(chat_message_label_, LV_ALIGN_CENTER, 0, 0);

    /* Status bar */
    lv_obj_set_flex_flow(status_bar_, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(status_bar_, 0, 0);
    lv_obj_set_style_border_width(status_bar_, 0, 0);
    lv_obj_set_style_pad_column(status_bar_, 0, 0);
    lv_obj_set_style_pad_left(status_bar_, 2, 0);
    lv_obj_set_style_pad_right(status_bar_, 2, 0);

    network_label_ = lv_label_create(status_bar_);
    lv_label_set_text(network_label_, "");
    lv_obj_set_style_text_font(network_label_, fonts_.icon_font, 0);
    lv_obj_set_style_text_color(network_label_, current_theme_.text, 0);

    notification_label_ = lv_label_create(status_bar_);
    lv_obj_set_flex_grow(notification_label_, 1);
    lv_obj_set_style_text_align(notification_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(notification_label_, current_theme_.text, 0);
    lv_label_set_text(notification_label_, "");
    lv_obj_add_flag(notification_label_, LV_OBJ_FLAG_HIDDEN);

    status_label_ = lv_label_create(status_bar_);
    lv_obj_set_flex_grow(status_label_, 1);
    lv_label_set_long_mode(status_label_, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(status_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(status_label_, current_theme_.text, 0);
    lv_label_set_text(status_label_, Lang::Strings::INITIALIZING);
    mute_label_ = lv_label_create(status_bar_);
    lv_label_set_text(mute_label_, "");
    lv_obj_set_style_text_font(mute_label_, fonts_.icon_font, 0);
    lv_obj_set_style_text_color(mute_label_, current_theme_.text, 0);

    battery_label_ = lv_label_create(status_bar_);
    lv_label_set_text(battery_label_, "");
    lv_obj_set_style_text_font(battery_label_, fonts_.icon_font, 0);
    lv_obj_set_style_text_color(battery_label_, current_theme_.text, 0);

    // 创建电池百分比文字标签
    battery_percent_label_ = lv_label_create(status_bar_);
    lv_label_set_text(battery_percent_label_, "---%");  // 初始占位文本
    lv_obj_set_style_text_font(battery_percent_label_, fonts_.text_font, 0);
    lv_obj_set_style_text_color(battery_percent_label_, current_theme_.text, 0);
    lv_obj_set_style_margin_left(battery_percent_label_, 2, 0);

    low_battery_popup_ = lv_obj_create(screen);
    lv_obj_set_scrollbar_mode(low_battery_popup_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_size(low_battery_popup_, LV_HOR_RES * 0.9, fonts_.text_font->line_height * 2);
    lv_obj_align(low_battery_popup_, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(low_battery_popup_, current_theme_.low_battery, 0);
    lv_obj_set_style_radius(low_battery_popup_, 10, 0);
    low_battery_label_ = lv_label_create(low_battery_popup_);
    lv_label_set_text(low_battery_label_, Lang::Strings::BATTERY_NEED_CHARGE);
    lv_obj_set_style_text_color(low_battery_label_, lv_color_white(), 0);
    lv_obj_center(low_battery_label_);
    lv_obj_add_flag(low_battery_popup_, LV_OBJ_FLAG_HIDDEN);
    
    // Initialize time screen
    CreateTimeScreen();
}

namespace {
void PlaceCaptionUnder(lv_obj_t* label, lv_obj_t* anchor);
void PlaceCaptionCenter(lv_obj_t* label, const lv_font_t* font);
}

void LcdDisplay::SetPreviewImage(const lv_img_dsc_t* img_dsc) {
    DisplayLockGuard lock(this);
    if (preview_image_ == nullptr) {
        return;
    }
    
    ResetCaptionScroll();
    if (img_dsc != nullptr) {
        preview_image_pinned_ = true;
        // 在当前尺寸基础上缩小到 80%：屏宽 36%，屏高 30%
        lv_obj_set_size(preview_image_, width_ * 9 / 25, height_ * 3 / 10);
        // 控件不参与布局、停在开机图的左上角，缩小后要自己居中。
        lv_obj_align(preview_image_, LV_ALIGN_CENTER, 0, 0);
        lv_obj_set_style_translate_y(preview_image_, -12, 0);
        // 动态 PNG 描述符会复用同一地址，必须丢弃旧解码缓存后再设置图片源
        lv_image_cache_drop(img_dsc);
        lv_image_set_src(preview_image_, nullptr);
        lv_image_set_src(preview_image_, img_dsc);
        if (img_dsc->header.w > 0) {
            // 按宽度适配到控件宽度（256=100%）
            const lv_coord_t zoom = (256 * (width_ * 9 / 25)) / img_dsc->header.w;
            lv_image_set_scale(preview_image_, zoom > 256 ? 256 : zoom);
        } else {
            lv_image_set_scale(preview_image_, 256);
        }
        lv_obj_remove_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
        // 隐藏emotion_label_
        if (emotion_label_ != nullptr) {
            lv_obj_add_flag(emotion_label_, LV_OBJ_FLAG_HIDDEN);
        }
        // 字幕默认居中，会压在照片上：先清掉旧字，后续字幕放到照片下方。
        if (chat_message_label_ != nullptr) {
            lv_label_set_text(chat_message_label_, "");
            PlaceCaptionUnder(chat_message_label_, preview_image_);
        }
    } else {
        preview_image_pinned_ = false;
        lv_obj_set_style_translate_y(preview_image_, 0, 0);
        lv_obj_set_pos(preview_image_, logo_pos_x_, logo_pos_y_);
        lv_image_set_src(preview_image_, nullptr);
        // 隐藏预览图片并显示emotion_label_
        lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
        if (emotion_label_ != nullptr) {
            lv_obj_remove_flag(emotion_label_, LV_OBJ_FLAG_HIDDEN);
        }
        if (chat_message_label_ != nullptr) {
            PlaceCaptionCenter(chat_message_label_, fonts_.text_font);
        }
    }
}
#endif

// Called with the LVGL lock when this label is repurposed for another view.
void LcdDisplay::ResetCaptionScroll() {
    if (chat_message_label_ && caption_first_row_ != 0) {
        lv_obj_scroll_to_y(chat_message_label_, 0, LV_ANIM_OFF);
    }
    caption_first_row_ = 0;
}

void LcdDisplay::ShowKaraokeLine(const char* text, size_t spoken_chars) {
    DisplayLockGuard lock(this);
    if (chat_message_label_ == nullptr || content_ == nullptr) {
        return;
    }
    lv_obj_t* label = chat_message_label_;
    text = text ? text : "";
    // Caption styles are set when the label is created or the theme changes.
    lv_obj_update_layout(label);
    lv_area_t area;
    lv_area_t viewport;
    lv_obj_get_content_coords(label, &area);
    lv_obj_get_content_coords(content_, &viewport);
    // Under the camera image the label grows to fit its text. Its visible
    // height is the remaining space in the parent, even when the old page is short.
    int32_t bottom = viewport.y2;
    const bool fixed_height = lv_obj_get_style_height(label, LV_PART_MAIN) != LV_SIZE_CONTENT;
    if (fixed_height) {
        bottom = std::min(bottom, area.y2);
    }
    const int32_t height = bottom - std::max(area.y1, viewport.y1) + 1;
    const int32_t width = lv_area_get_width(&area);
    const auto* font = lv_obj_get_style_text_font(label, LV_PART_MAIN);
    if (height <= 0 || width <= 0 || font == nullptr) {
        return;
    }
    const int32_t line_space = lv_obj_get_style_text_line_space(label, LV_PART_MAIN);
    const int32_t line_pitch = std::max<int32_t>(1, lv_font_get_line_height(font) + line_space);
    const int32_t lines = std::max<int32_t>(1, (height + line_space) / line_pitch);
    const int32_t letter_space = lv_obj_get_style_text_letter_space(label, LV_PART_MAIN);

    const std::string_view incoming(text);
    const bool same_layout = caption_font_ == font && caption_width_ == width &&
                             caption_letter_space_ == letter_space;
    const bool same_text = incoming == caption_text_;
    const bool appended = !same_text && !caption_text_.empty() &&
                          incoming.size() > caption_text_.size() &&
                          incoming.substr(0, caption_text_.size()) == caption_text_;
    const bool continuous = same_layout && caption_lines_ == lines && (same_text || appended);
    caption_lines_ = lines;
    if (caption_rows_.empty() || !same_layout || !same_text) {
        if (appended && same_layout && caption_rows_.size() >= 2) {
            // The old final word can change how the previous row breaks when
            // more letters arrive. Rewrap the final two rows with LVGL.
            caption_rows_.pop_back();
        } else {
            caption_rows_.clear();
            caption_rows_.push_back({0, 0});
        }
        caption_text_ = text;
        caption_font_ = font;
        caption_width_ = width;
        caption_letter_space_ = letter_space;
        size_t byte = caption_rows_.back().byte_start;
        size_t chars = caption_rows_.back().char_start;
        while (byte < caption_text_.size()) {
            // Use the exact wrap routine used by LV_LABEL_LONG_WRAP, including
            // CJK, mixed-width words, explicit line breaks and the active font.
            const char* line = caption_text_.c_str() + byte;
            const uint32_t bytes = lv_text_get_next_line(line, LV_TEXT_LEN_MAX, font,
                letter_space, width, nullptr, LV_TEXT_FLAG_NONE);
            if (bytes == 0) {
                break;
            }
            chars += lv_text_encoded_get_char_id(line, bytes);
            byte += bytes;
            if (byte < caption_text_.size()) {
                caption_rows_.push_back({byte, chars});
            }
        }
    }

    const auto next = std::upper_bound(caption_rows_.begin(), caption_rows_.end(), spoken_chars,
        [](size_t index, const CaptionRow& page) { return index < page.char_start; });
    const size_t row = static_cast<size_t>(next - caption_rows_.begin() - 1);
    const size_t visible = static_cast<size_t>(lines);
    const size_t first = row + 1 > visible ? row + 1 - visible : 0;
    // A fixed-height label clips the outgoing row during the animation.
    // Keep at most one extra row in LVGL, even for a very long story.
    const bool scroll = fixed_height && first > 0;
    const size_t window_start = scroll ? first - 1 : first;
    const size_t start = caption_rows_[window_start].byte_start;
    const size_t after = first + visible;
    const size_t end = after < caption_rows_.size() ? caption_rows_[after].byte_start : caption_text_.size();
    const std::string_view page(caption_text_.data() + start, end - start);
    const char* current = lv_label_get_text(label);
    const bool page_changed = !current || page != current;
    const bool move_one_row = scroll && continuous && first == caption_first_row_ + 1;

    // Rebase to the top of the new, overlapping window before animating it.
    // LVGL paints after the lock is released, so the rebase isn't displayed.
    if (fixed_height && (!continuous || first != caption_first_row_)) {
        lv_obj_scroll_to_y(label, 0, LV_ANIM_OFF);
    }
    if (page_changed) {
        lv_label_set_text(label, std::string(page).c_str());
    }
    if (scroll && (page_changed || first != caption_first_row_ || !continuous)) {
        // A cumulative update within the same row can arrive mid-animation.
        // Keep the existing animation if it is already moving to this row.
        lv_point_t target;
        lv_obj_get_scroll_end(label, &target);
        if (target.y != line_pitch) {
            lv_obj_scroll_to_y(label, line_pitch, move_one_row ? LV_ANIM_ON : LV_ANIM_OFF);
        }
    }
    caption_first_row_ = first;
}

namespace {
void PlaceBlufiCaption(lv_obj_t* label, lv_obj_t* layout) {
    if (label == nullptr || layout == nullptr) {
        return;
    }
    if (lv_obj_get_parent(label) != layout) {
        lv_obj_set_parent(label, layout);
    }
    lv_obj_remove_flag(label, LV_OBJ_FLAG_FLOATING);
    lv_obj_remove_flag(label, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_set_width(label, LV_PCT(100));
    lv_obj_set_height(label, LV_SIZE_CONTENT);
    lv_obj_set_style_text_line_space(label, 2, 0);
    lv_label_set_long_mode(label, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(layout, LV_ALIGN_TOP_MID, 0, 0);
}

void PlaceCaptionUnder(lv_obj_t* label, lv_obj_t* anchor) {
    if (label == nullptr || anchor == nullptr) {
        return;
    }
    lv_obj_set_width(label, LV_HOR_RES * 0.92);
    lv_obj_set_height(label, LV_SIZE_CONTENT);
    lv_obj_set_style_text_line_space(label, 2, 0);
    lv_label_set_long_mode(label, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_update_layout(lv_obj_get_parent(anchor));
    lv_obj_align_to(label, anchor, LV_ALIGN_OUT_BOTTOM_MID, 0, 4);
    lv_obj_move_foreground(label);
}

void PlaceCaptionCenter(lv_obj_t* label, const lv_font_t* font) {
    if (label == nullptr) {
        return;
    }
    const int line_h = font != nullptr && font->line_height > 0 ? font->line_height : 25;
    lv_obj_set_width(label, LV_HOR_RES * 0.9);
    lv_obj_set_height(label, line_h * 4);
    lv_obj_set_style_text_line_space(label, 0, 0);
    lv_label_set_long_mode(label, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
}
}

#if !CONFIG_USE_WECHAT_MESSAGE_STYLE
void LcdDisplay::SetChatMessage(const char* role, const char* content) {
    DisplayLockGuard lock(this);
    ResetCaptionScroll();
    Display::SetChatMessage(role, content);
    if (chat_message_label_ == nullptr) {
        return;
    }
    if (blufi_layout_ != nullptr && !lv_obj_has_flag(blufi_layout_, LV_OBJ_FLAG_HIDDEN)) {
        PlaceBlufiCaption(chat_message_label_, blufi_layout_);
        return;
    }
    if (preview_image_ != nullptr && !lv_obj_has_flag(preview_image_, LV_OBJ_FLAG_HIDDEN) &&
        lv_image_get_src(preview_image_) == &xiaocheng_big) {
        PlaceCaptionUnder(chat_message_label_, preview_image_);
    }
}
#endif

void LcdDisplay::SetEmotion(const char* emotion) {
    DisplayLockGuard lock(this);
    if (preview_image_ == nullptr) {
        return;
    }

    const bool is_bluefi = (strcmp(emotion, "bluefi") == 0);

    // 配网 UI（蓝牙/WiFi）切换必须始终生效，不能被摄像头预览钉住短路。
    if (is_bluefi) {
        ResetCaptionScroll();
        preview_image_pinned_ = false;
        lv_obj_set_style_translate_y(preview_image_, 0, 0);
        lv_obj_set_pos(preview_image_, logo_pos_x_, logo_pos_y_);
        lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);

        if (blufi_layout_ == nullptr) {
            // 用 chat_message_label_ 来显示底部蓝牙名+MAC
            blufi_info_label_ = chat_message_label_;

            blufi_layout_ = lv_obj_create(content_);
            lv_obj_add_flag(blufi_layout_, LV_OBJ_FLAG_IGNORE_LAYOUT);
            lv_obj_add_flag(blufi_layout_, LV_OBJ_FLAG_FLOATING);
            lv_obj_set_width(blufi_layout_, LV_PCT(100));
            lv_obj_set_height(blufi_layout_, LV_SIZE_CONTENT);
            lv_obj_set_style_pad_all(blufi_layout_, 0, 0);
            lv_obj_set_style_border_width(blufi_layout_, 0, 0);
            lv_obj_set_style_bg_opa(blufi_layout_, LV_OPA_TRANSP, 0);
            lv_obj_set_flex_flow(blufi_layout_, LV_FLEX_FLOW_COLUMN);
            lv_obj_set_flex_align(blufi_layout_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_scrollbar_mode(blufi_layout_, LV_SCROLLBAR_MODE_OFF);
            lv_obj_align(blufi_layout_, LV_ALIGN_TOP_MID, 0, 0);

            lv_obj_t* row = lv_obj_create(blufi_layout_);
            lv_obj_set_width(row, LV_SIZE_CONTENT);
            lv_obj_set_height(row, LV_SIZE_CONTENT);
            lv_obj_set_style_pad_all(row, 0, 0);
            lv_obj_set_style_border_width(row, 0, 0);
            lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
            lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
            lv_obj_set_flex_align(row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_scrollbar_mode(row, LV_SCROLLBAR_MODE_OFF);

            lv_obj_t* qr_img = lv_image_create(row);
            lv_image_set_src(qr_img, &xiaocheng);
            lv_obj_set_size(qr_img, 101, 101);

            lv_obj_t* right_col = lv_obj_create(row);
            lv_obj_set_width(right_col, LV_SIZE_CONTENT);
            lv_obj_set_height(right_col, LV_SIZE_CONTENT);
            lv_obj_set_style_pad_all(right_col, 4, 0);
            lv_obj_set_style_border_width(right_col, 0, 0);
            lv_obj_set_style_bg_opa(right_col, LV_OPA_TRANSP, 0);
            lv_obj_set_scrollbar_mode(right_col, LV_SCROLLBAR_MODE_OFF);

            lv_obj_t* steps_label = lv_label_create(right_col);
            lv_label_set_text(steps_label,
                "1.点配网绑定\n"
                "2.选蓝牙配网\n"
                "3.连接蓝牙\n"
                "4.扫描WiFi\n"
                "5.连接WiFi");
            lv_label_set_long_mode(steps_label, LV_LABEL_LONG_WRAP);
            lv_obj_set_width(steps_label, 150);
            lv_obj_set_style_text_color(steps_label, current_theme_.text, 0);
        }
        lv_obj_remove_flag(blufi_layout_, LV_OBJ_FLAG_HIDDEN);
        if (blufi_info_label_ != nullptr) {
            lv_obj_remove_flag(blufi_info_label_, LV_OBJ_FLAG_HIDDEN);
        }
        if (chat_message_label_ != nullptr) {
            lv_obj_remove_flag(chat_message_label_, LV_OBJ_FLAG_HIDDEN);
        }
        PlaceBlufiCaption(chat_message_label_, blufi_layout_);
        return;
    }

    // 离开蓝牙配网（例如切到 WiFi 热点配网）时立刻隐藏 blufi 布局
    if (blufi_layout_ != nullptr) {
        lv_obj_add_flag(blufi_layout_, LV_OBJ_FLAG_HIDDEN);
    }
    if (chat_message_label_ != nullptr && content_ != nullptr &&
        lv_obj_get_parent(chat_message_label_) == blufi_layout_) {
        lv_obj_set_parent(chat_message_label_, content_);
        lv_obj_add_flag(chat_message_label_, LV_OBJ_FLAG_FLOATING);
        lv_obj_add_flag(chat_message_label_, LV_OBJ_FLAG_IGNORE_LAYOUT);
    }
    if (chat_message_label_ != nullptr) {
        lv_obj_remove_flag(chat_message_label_, LV_OBJ_FLAG_HIDDEN);
    }

    // QR/camera preview must not be hidden by later LLM emotion packets.
    if (preview_image_pinned_) {
        return;
    }

    if (strcmp(emotion, "link") == 0 || strcmp(emotion, "activating") == 0) {
        // Follow the reference firmware's boot-activation vertical position:
        // preview_image_ starts at logo_pos_y_, which leaves room below for
        // the 3-line code + 2-line MAC caption on the 320x240 panel. Centering
        // the QR vertically (2.3.1) pushed the last MAC line past the bottom.
        // Keep X centered so the block does not sit at the logo's left edge.
        ResetCaptionScroll();
        const lv_coord_t qr_size = height_ * 3 / 8;
        lv_obj_set_size(preview_image_, qr_size, qr_size);
        lv_obj_set_style_translate_y(preview_image_, 0, 0);
        lv_obj_align(preview_image_, LV_ALIGN_TOP_MID, 0, logo_pos_y_);
        lv_image_set_src(preview_image_, &xiaocheng_big);
        if (xiaocheng_big.header.w > 0) {
            lv_image_set_scale(preview_image_, (256 * qr_size) / xiaocheng_big.header.w);
        }
        lv_obj_remove_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
        PlaceCaptionUnder(chat_message_label_, preview_image_);
    } else {
        lv_image_set_scale(preview_image_, 256);
        lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
        PlaceCaptionCenter(chat_message_label_, fonts_.text_font);
    }
}

void LcdDisplay::SetIcon(const char* icon) {
    DisplayLockGuard lock(this);
    if (emotion_label_ == nullptr) {
        return;
    }
    lv_obj_set_style_text_font(emotion_label_, &font_awesome_30_4, 0);
    lv_label_set_text(emotion_label_, icon);

#if !CONFIG_USE_WECHAT_MESSAGE_STYLE
    // 显示emotion_label_，隐藏preview_image_
    lv_obj_remove_flag(emotion_label_, LV_OBJ_FLAG_HIDDEN);
    if (preview_image_ != nullptr) {
        lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
    }
#endif
}

void LcdDisplay::SetTheme(const std::string& theme_name) {
    DisplayLockGuard lock(this);
    
    if (theme_name == "dark" || theme_name == "DARK") {
        current_theme_ = DARK_THEME;
    } else if (theme_name == "light" || theme_name == "LIGHT") {
        current_theme_ = LIGHT_THEME;
    } else {
        // Invalid theme name, return false
        ESP_LOGE(TAG, "Invalid theme name: %s", theme_name.c_str());
        return;
    }
    
    // Get the active screen
    lv_obj_t* screen = lv_screen_active();
    
    // Update the screen colors
    lv_obj_set_style_bg_color(screen, current_theme_.background, 0);
    lv_obj_set_style_text_color(screen, current_theme_.text, 0);
    
    // Update container colors
    if (container_ != nullptr) {
        lv_obj_set_style_bg_color(container_, current_theme_.background, 0);
        lv_obj_set_style_border_color(container_, current_theme_.border, 0);
    }
    
    // Update status bar colors
    if (status_bar_ != nullptr) {
        lv_obj_set_style_bg_color(status_bar_, current_theme_.background, 0);
        lv_obj_set_style_text_color(status_bar_, current_theme_.text, 0);
        
        // Update status bar elements
        if (network_label_ != nullptr) {
            lv_obj_set_style_text_color(network_label_, current_theme_.text, 0);
        }
        if (status_label_ != nullptr) {
            lv_obj_set_style_text_color(status_label_, current_theme_.text, 0);
        }
        if (notification_label_ != nullptr) {
            lv_obj_set_style_text_color(notification_label_, current_theme_.text, 0);
        }
        if (mute_label_ != nullptr) {
            lv_obj_set_style_text_color(mute_label_, current_theme_.text, 0);
        }
        if (battery_label_ != nullptr) {
            lv_obj_set_style_text_color(battery_label_, current_theme_.text, 0);
        }
        if (emotion_label_ != nullptr) {
            lv_obj_set_style_text_color(emotion_label_, current_theme_.text, 0);
        }
    }
    
    // Update content area colors
    if (content_ != nullptr) {
        lv_obj_set_style_bg_color(content_, current_theme_.chat_background, 0);
        lv_obj_set_style_border_color(content_, current_theme_.border, 0);
        
        // If we have the chat message style, update all message bubbles
#if CONFIG_USE_WECHAT_MESSAGE_STYLE
        // Iterate through all children of content (message containers or bubbles)
        uint32_t child_count = lv_obj_get_child_cnt(content_);
        for (uint32_t i = 0; i < child_count; i++) {
            lv_obj_t* obj = lv_obj_get_child(content_, i);
            if (obj == nullptr) continue;
            
            lv_obj_t* bubble = nullptr;
            
            // 检查这个对象是容器还是气泡
            // 如果是容器（用户或系统消息），则获取其子对象作为气泡
            // 如果是气泡（助手消息），则直接使用
            if (lv_obj_get_child_cnt(obj) > 0) {
                // 可能是容器，检查它是否为用户或系统消息容器
                // 用户和系统消息容器是透明的
                lv_opa_t bg_opa = lv_obj_get_style_bg_opa(obj, 0);
                if (bg_opa == LV_OPA_TRANSP) {
                    // 这是用户或系统消息的容器
                    bubble = lv_obj_get_child(obj, 0);
                } else {
                    // 这可能是助手消息的气泡自身
                    bubble = obj;
                }
            } else {
                // 没有子元素，可能是其他UI元素，跳过
                continue;
            }
            
            if (bubble == nullptr) continue;
            
            // 使用保存的用户数据来识别气泡类型
            void* bubble_type_ptr = lv_obj_get_user_data(bubble);
            if (bubble_type_ptr != nullptr) {
                const char* bubble_type = static_cast<const char*>(bubble_type_ptr);
                
                // 根据气泡类型应用正确的颜色
                if (strcmp(bubble_type, "user") == 0) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.user_bubble, 0);
                } else if (strcmp(bubble_type, "assistant") == 0) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.assistant_bubble, 0); 
                } else if (strcmp(bubble_type, "system") == 0) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.system_bubble, 0);
                } else if (strcmp(bubble_type, "image") == 0) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.system_bubble, 0);
                }
                
                // Update border color
                lv_obj_set_style_border_color(bubble, current_theme_.border, 0);
                
                // Update text color for the message
                if (lv_obj_get_child_cnt(bubble) > 0) {
                    lv_obj_t* text = lv_obj_get_child(bubble, 0);
                    if (text != nullptr) {
                        // 根据气泡类型设置文本颜色
                        if (strcmp(bubble_type, "system") == 0) {
                            lv_obj_set_style_text_color(text, current_theme_.system_text, 0);
                        } else {
                            lv_obj_set_style_text_color(text, current_theme_.text, 0);
                        }
                    }
                }
            } else {
                // 如果没有标记，回退到之前的逻辑（颜色比较）
                // ...保留原有的回退逻辑...
                lv_color_t bg_color = lv_obj_get_style_bg_color(bubble, 0);
            
                // 改进bubble类型检测逻辑，不仅使用颜色比较
                bool is_user_bubble = false;
                bool is_assistant_bubble = false;
                bool is_system_bubble = false;
            
                // 检查用户bubble
                if (lv_color_eq(bg_color, DARK_USER_BUBBLE_COLOR) || 
                    lv_color_eq(bg_color, LIGHT_USER_BUBBLE_COLOR) ||
                    lv_color_eq(bg_color, current_theme_.user_bubble)) {
                    is_user_bubble = true;
                }
                // 检查系统bubble
                else if (lv_color_eq(bg_color, DARK_SYSTEM_BUBBLE_COLOR) || 
                         lv_color_eq(bg_color, LIGHT_SYSTEM_BUBBLE_COLOR) ||
                         lv_color_eq(bg_color, current_theme_.system_bubble)) {
                    is_system_bubble = true;
                }
                // 剩余的都当作助手bubble处理
                else {
                    is_assistant_bubble = true;
                }
            
                // 根据bubble类型应用正确的颜色
                if (is_user_bubble) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.user_bubble, 0);
                } else if (is_assistant_bubble) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.assistant_bubble, 0);
                } else if (is_system_bubble) {
                    lv_obj_set_style_bg_color(bubble, current_theme_.system_bubble, 0);
                }
                
                // Update border color
                lv_obj_set_style_border_color(bubble, current_theme_.border, 0);
                
                // Update text color for the message
                if (lv_obj_get_child_cnt(bubble) > 0) {
                    lv_obj_t* text = lv_obj_get_child(bubble, 0);
                    if (text != nullptr) {
                        // 回退到颜色检测逻辑
                        if (lv_color_eq(bg_color, current_theme_.system_bubble) ||
                            lv_color_eq(bg_color, DARK_SYSTEM_BUBBLE_COLOR) || 
                            lv_color_eq(bg_color, LIGHT_SYSTEM_BUBBLE_COLOR)) {
                            lv_obj_set_style_text_color(text, current_theme_.system_text, 0);
                        } else {
                            lv_obj_set_style_text_color(text, current_theme_.text, 0);
                        }
                    }
                }
            }
        }
#else
        // Simple UI mode - just update the main chat message
        if (chat_message_label_ != nullptr) {
            lv_obj_set_style_text_color(chat_message_label_, current_theme_.text, 0);
        }
        
        if (emotion_label_ != nullptr) {
            lv_obj_set_style_text_color(emotion_label_, current_theme_.text, 0);
        }
#endif
    }
    
    // Update low battery popup
    if (low_battery_popup_ != nullptr) {
        lv_obj_set_style_bg_color(low_battery_popup_, current_theme_.low_battery, 0);
    }

    // No errors occurred. Save theme to settings
    Display::SetTheme(theme_name);
}
