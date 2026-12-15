#ifndef LCD_DISPLAY_H
#define LCD_DISPLAY_H

#include "display.h"

#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <font_emoji.h>

#include <atomic>
#include <string>
#include <vector>

// Theme color structure
struct ThemeColors {
    lv_color_t background;
    lv_color_t text;
    lv_color_t chat_background;
    lv_color_t user_bubble;
    lv_color_t assistant_bubble;
    lv_color_t system_bubble;
    lv_color_t system_text;
    lv_color_t border;
    lv_color_t low_battery;
};


class LcdDisplay : public Display {
protected:
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    
    lv_draw_buf_t draw_buf_;
    lv_obj_t* status_bar_ = nullptr;
    lv_obj_t* content_ = nullptr;
    lv_obj_t* container_ = nullptr;
    lv_obj_t* side_bar_ = nullptr;
    lv_obj_t* preview_image_ = nullptr;
    // Dynamic preview (camera/QR) remains visible until SetPreviewImage(nullptr).
    bool preview_image_pinned_ = false;
    lv_coord_t logo_pos_x_ = 0;
    lv_coord_t logo_pos_y_ = 0;
    lv_obj_t* blufi_layout_ = nullptr;      // 蓝牙配网：左图右文容器
    lv_obj_t* blufi_info_label_ = nullptr;  // 蓝牙配网底部信息标签
    struct CaptionRow {
        size_t byte_start;
        size_t char_start;
    };
    std::string caption_text_;
    std::vector<CaptionRow> caption_rows_;
    size_t caption_first_row_ = 0;
    void ResetCaptionScroll();
    const lv_font_t* caption_font_ = nullptr;
    int32_t caption_width_ = 0;
    int32_t caption_lines_ = 0;
    int32_t caption_letter_space_ = 0;
    DisplayFonts fonts_;
    ThemeColors current_theme_;

    void SetupUI();
    virtual bool Lock(int timeout_ms = 0) override;
    virtual void Unlock() override;
    

    //新的界面函数和指针
    void CreateTimeScreen();
    void UpdateTimeDisplay();
    void ShowTimeScreen();
    void HideTimeScreen();
    lv_obj_t* time_screen_ = nullptr;
    lv_obj_t* time_label_ = nullptr;
    lv_obj_t* date_label_ = nullptr;
    lv_obj_t* caption_view_ = nullptr;
    lv_obj_t* volume_overlay_ = nullptr;
    lv_obj_t* volume_icon_ = nullptr;
    lv_obj_t* volume_bar_ = nullptr;
    lv_obj_t* volume_value_ = nullptr;
    esp_timer_handle_t volume_hide_timer_ = nullptr;
    std::atomic<int64_t> volume_osd_until_us_{0};
    lv_obj_t* charge_only_overlay_ = nullptr;
    lv_obj_t* charge_only_icon_ = nullptr;
    lv_obj_t* charge_only_percent_ = nullptr;
    lv_obj_t* charge_only_unit_ = nullptr;

    void EnsureVolumeOverlay();
    void EnsureChargeOnlyOverlay();


protected:
    // 添加protected构造函数
    LcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, DisplayFonts fonts, int width, int height);
    
public:
    ~LcdDisplay();
    virtual void SetEmotion(const char* emotion) override;
    virtual void SetIcon(const char* icon) override;
    virtual void SetPreviewImage(const lv_img_dsc_t* img_dsc) override;
    virtual void ShowKaraokeLine(const char* text, size_t spoken_chars) override;
#if CONFIG_USE_WECHAT_MESSAGE_STYLE
    virtual void SetChatMessage(const char* role, const char* content) override;
#else
    virtual void SetChatMessage(const char* role, const char* content) override;
#endif  
    virtual void SetPowerSaveMode(bool on) override;
    virtual void RefreshTimeScreenNow() override;
    virtual void ShowVolume(int volume) override;
    /** 关机后充电：整屏只留充电图标和电量百分比。 */
    void ShowChargeOnly(int percent);
    void HideChargeOnly();

    // Add theme switching function
    virtual void SetTheme(const std::string& theme_name) override;
    virtual void UpdateStatusBar(bool update_all = false) override;
};

// RGB LCD显示器
class RgbLcdDisplay : public LcdDisplay {
public:
    RgbLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                  int width, int height, int offset_x, int offset_y,
                  bool mirror_x, bool mirror_y, bool swap_xy,
                  DisplayFonts fonts);
};

// MIPI LCD显示器
class MipiLcdDisplay : public LcdDisplay {
public:
    MipiLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                   int width, int height, int offset_x, int offset_y,
                   bool mirror_x, bool mirror_y, bool swap_xy,
                   DisplayFonts fonts);
};

// // SPI LCD显示器
class SpiLcdDisplay : public LcdDisplay {
public:
    SpiLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                  int width, int height, int offset_x, int offset_y,
                  bool mirror_x, bool mirror_y, bool swap_xy,
                  DisplayFonts fonts);
};

// QSPI LCD显示器
class QspiLcdDisplay : public LcdDisplay {
public:
    QspiLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                   int width, int height, int offset_x, int offset_y,
                   bool mirror_x, bool mirror_y, bool swap_xy,
                   DisplayFonts fonts);
};

// MCU8080 LCD显示器
class Mcu8080LcdDisplay : public LcdDisplay {
public:
    Mcu8080LcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                      int width, int height, int offset_x, int offset_y,
                      bool mirror_x, bool mirror_y, bool swap_xy,
                      DisplayFonts fonts);
};
// 在这里添加 
extern const lv_img_dsc_t xiaocheng;
#endif // LCD_DISPLAY_H
