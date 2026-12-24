/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
/*
 * M5Stack Tab5: ESP32-P4 (16 MB flash, 32 MB PSRAM) with a 5" 720x1280
 * MIPI-DSI panel, ES8388 speaker codec, ES7210 dual-mic AEC front end, an
 * NP-F550 battery (IP2326 charger, INA226 gauge), and an ESP32-C6-MINI-1U
 * for Wi-Fi and BLE over SDIO (ESP-Hosted). The panel ships in three
 * revisions (ILI9881C + GT911, ST7123 TDDI, ST7121 TDDI); Espressif's BSP
 * (espressif/m5stack_tab5) probes the touch controller at boot and picks
 * the panel driver, DPI timings and touch driver to match, so this board
 * drives the display through the BSP's low-level handles and LVGL through
 * esp_lv_adapter, as the Waveshare P4 3.5 board does.
 *
 * The panel is portrait-native; the UI runs landscape (1280x720) through
 * the adapter's 90-degree rotation. There is no talk key: the power
 * button belongs to the board's PMS150G power MCU, so talking and pairing
 * confirmation are on-screen (touch_talk). BOOT (GPIO35) is the SAFE-mode
 * key.
 *
 * Board control lines live on two PI4IOE5V6408 expanders: 0x43 (speaker
 * amp P1, LCD enable P4, touch enable P5) and 0x44 (C6 3V3 rail P0, USB
 * 5V P3, power-off pulse P4, quick-charge P5 active low, charge status
 * P6, charge enable P7). Pin facts: the BSP's m5stack_tab5.h, M5Stack's
 * Tab5 documentation, and the espp Tab5 component.
 */
#include <stdlib.h>

#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp/touch.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_io_expander.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_private/startup_internal.h"
#include "esp_timer.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "muse_adapter_draw.h"
#include "muse_audio.h"
#include "muse_board.h"
#include "muse_lcd_touch_read.h"
#include "muse_mem.h"

static const char *TAG = "board";

#define TAB5_W 1280     /* the UI's landscape width; the panel is 720x1280 */
#define TAB5_H 720
#define BOOT_GPIO GPIO_NUM_35
#define BACKLIGHT_GPIO GPIO_NUM_22

/* The second expander (0x44): the C6 rail, charging and power-off. */
#define EXP1_CHARGE_EN IO_EXPANDER_PIN_NUM_7
#define EXP1_CHG_STAT IO_EXPANDER_PIN_NUM_6
#define EXP1_QUICK_CHARGE IO_EXPANDER_PIN_NUM_5
#define EXP1_POWER_OFF IO_EXPANDER_PIN_NUM_4

/* INA226 battery gauge on the internal I2C bus, 5 mOhm shunt. */
#define INA226_ADDR 0x41
#define INA226_REG_CONFIG 0x00
#define INA226_REG_BUS_V 0x02
#define INA226_REG_CURRENT 0x04
#define INA226_REG_CAL 0x05
/* AVG 16, 1.1 ms conversions, shunt+bus continuous (bit 14 kept set). */
#define INA226_CONFIG 0x4527
/* CAL for a 100 uA current LSB across 5 mOhm: 0.00512 / (0.0001 * 0.005). */
#define INA226_CAL 10240

static i2c_master_dev_handle_t s_ina226;
static esp_lcd_panel_handle_t s_panel;
static int s_brightness;

static esp_err_t ina226_write(uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)val };
    return i2c_master_transmit(s_ina226, buf, sizeof(buf), 100);
}

static esp_err_t ina226_read(uint8_t reg, uint16_t *val)
{
    uint8_t buf[2];
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(s_ina226, &reg, 1, buf, sizeof(buf), 100), TAG, "ina226 read");
    *val = ((uint16_t)buf[0] << 8) | buf[1];
    return ESP_OK;
}

/* Bus voltage in mV, or -1 when the gauge doesn't answer. */
static int ina226_bus_mv(void)
{
    uint16_t raw;
    if (!s_ina226 || ina226_read(INA226_REG_BUS_V, &raw) != ESP_OK) {
        return -1;
    }
    return (int)raw * 5 / 4;    /* 1.25 mV per LSB */
}

static esp_err_t ina226_init(void)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = INA226_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bsp_i2c_get_handle(), &dev_cfg, &s_ina226), TAG, "ina226 add");
    ESP_RETURN_ON_ERROR(ina226_write(INA226_REG_CONFIG, INA226_CONFIG), TAG, "ina226 config");
    ESP_RETURN_ON_ERROR(ina226_write(INA226_REG_CAL, INA226_CAL), TAG, "ina226 cal");
    return ESP_OK;
}

static esp_err_t exp1_set(uint32_t pin, int level)
{
    esp_io_expander_handle_t exp = bsp_io_expander1_init();
    ESP_RETURN_ON_FALSE(exp, ESP_ERR_INVALID_STATE, TAG, "expander 0x44");
    ESP_RETURN_ON_ERROR(esp_io_expander_set_dir(exp, pin, IO_EXPANDER_OUTPUT), TAG, "expander dir");
    /* PI4IOE5V6408 resets with OUT_H_IM=0xFF: without push-pull the pin
     * floats and set_level only latches a register bit (charging never
     * enabled on any host). Clear high-impedance like stock M5Unified. */
    ESP_RETURN_ON_ERROR(esp_io_expander_set_output_mode(exp, pin, IO_EXPANDER_OUTPUT_MODE_PUSH_PULL), TAG, "expander push-pull");
    return esp_io_expander_set_level(exp, pin, level);
}

/* The C6's 3V3 rail is gated by expander 0x44 and its output state does
 * not survive power loss, but Wi-Fi/BLE bring-up (ESP-Hosted) runs before
 * board init. Power the rail early, before app_main, so the coprocessor
 * is up when the host looks for it. */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
ESP_SYSTEM_INIT_FN(tab5_c6_rail_early, CORE, BIT(0), 120)
#else
ESP_SYSTEM_INIT_FN(tab5_c6_rail_early, BIT(0), 120)
#endif
{
    bsp_i2c_init();
    bsp_io_expander_init();
    bsp_io_expander1_init();
    bsp_feature_enable(BSP_FEATURE_WIFI, true);
    return ESP_OK;
}

static esp_err_t init(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init");
    ESP_RETURN_ON_FALSE(bsp_io_expander_init(), ESP_ERR_INVALID_STATE, TAG, "expander 0x43");
    ESP_RETURN_ON_FALSE(bsp_io_expander1_init(), ESP_ERR_INVALID_STATE, TAG, "expander 0x44");

    /* The C6 rail was powered early (tab5_c6_rail_early); keep its EN
     * (GPIO15) parked high. ESP-Hosted pulses the slave reset itself. */
    ESP_RETURN_ON_ERROR(bsp_feature_enable(BSP_FEATURE_WIFI, true), TAG, "C6 power");
    gpio_config_t rst_cfg = {
        .pin_bit_mask = 1ULL << 15,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst_cfg);
    gpio_set_level(15, 1);

    /* Charging only with a battery in the bay, so the charger doesn't
     * retry into an empty slot. */
    {
        esp_io_expander_handle_t exp = bsp_io_expander1_init();
        if (exp) {
            esp_io_expander_set_dir(exp, EXP1_CHARGE_EN, IO_EXPANDER_OUTPUT);
            esp_io_expander_set_dir(exp, EXP1_QUICK_CHARGE, IO_EXPANDER_OUTPUT);
        }
    }
    /* Stock M5Unified leaves nCHG_QC_EN low (quick charge on); with
     * push-pull driving, QC-off makes the charger cycle. */
    exp1_set(EXP1_QUICK_CHARGE, 0);
    if (ina226_init() == ESP_OK) {
        int mv = ina226_bus_mv();
        if (mv > 4000) {
            /* Stock M5Unified drives CHG_EN (P7) high to charge. */
            exp1_set(EXP1_CHARGE_EN, 1);
        }
    } else {
        ESP_LOGW(TAG, "INA226 unavailable: no battery status");
    }
    return ESP_OK;
}

static bool safe_key(void)
{
    return muse_gpio_safe_key(BOOT_GPIO, true);
}

static void safe_display_off(void)
{
    muse_board_pin_hold(BACKLIGHT_GPIO, 0);
}

/* Touch polling on its own task: the ST7123 shares the BSP I2C bus with
 * the audio codecs, and a hung I2C transaction in LVGL's read would freeze
 * the UI loop. LVGL reads this cache. */
static esp_lcd_touch_handle_t s_tp_poll;
static esp_lcd_touch_point_data_t s_tp_pts[5];
static uint8_t s_tp_count;
static volatile int s_tp_report;   /* muse_lcd_report_t */
static volatile uint32_t s_tp_seq;
static volatile int64_t s_tp_last_us;

static void tab5_touch_poll_task(void *arg)
{
    (void)arg;
    for (;;) {
        esp_lcd_touch_point_data_t pts[5];
        uint8_t n = 0;
        muse_lcd_report_t r = MUSE_LCD_REPORT_SAME;
        uint8_t adv = 0;
        /* Only read when INT (GPIO23) is asserted; reading with no
         * report pending wedges the controller. INT deasserted is
         * finger up: report the release. */
        if (gpio_get_level(GPIO_NUM_23) != 0) {
            n = 0;
            r = MUSE_LCD_REPORT_NEW;
        } else if (
            esp_lcd_panel_io_rx_param(s_tp_poll->io, 0x0010, &adv, 1) == ESP_OK && (adv & 0x08)) {
            uint8_t mx = 0;
            esp_lcd_panel_io_rx_param(s_tp_poll->io, 0x0009, &mx, 1);
            /* Consume the full 10-report buffer (70 bytes); a partial
             * read leaves the report pending forever. */
            uint8_t raw[70] = {0};
            if (esp_lcd_panel_io_rx_param(s_tp_poll->io, 0x0014, raw, 70) == ESP_OK) {
                /* ST7123 down flag is bit 7 (0x80 held, 0x00 released). */
                if (raw[0] & 0x80) {
                    pts[0].x = ((raw[0] & 0x3f) << 8) | raw[1];
                    pts[0].y = (raw[2] << 8) | raw[3];
                    pts[0].strength = raw[4];
                    n = 1;
                }
                r = MUSE_LCD_REPORT_NEW;
            }
        }
        /* The adapter does not rotate touch points for ROTATE_90; map
         * portrait (720x1280) to landscape (1280x720). */
        for (int i = 0; i < n; i++) {
            uint16_t rx = pts[i].x, ry = pts[i].y;
            pts[i].x = ry;
            pts[i].y = 719 - rx;
        }
        /* Release debounce: INT flickers during a hold, so keep
         * reporting the last point until 600 ms pass with no down
         * report. */
        static esp_lcd_touch_point_data_t held_pt;
        static int64_t held_us;
        if (n > 0) {
            held_pt = pts[0];
            held_us = esp_timer_get_time();
        } else if (held_us && esp_timer_get_time() - held_us < 600000) {
            pts[0] = held_pt;
            n = 1;
            r = MUSE_LCD_REPORT_SAME;
        } else {
            held_us = 0;
        }
        memcpy(s_tp_pts, pts, sizeof(pts));
        s_tp_count = n;
        s_tp_report = (int)r;
        s_tp_last_us = esp_timer_get_time();
        s_tp_seq++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static esp_err_t tab5_touch_read(esp_lcd_touch_handle_t tp, esp_lcd_touch_point_data_t *points,
                                 uint8_t *count, uint8_t max_count, void *ctx)
{
    (void)tp;
    (void)ctx;
    static uint32_t seen_seq;
    static esp_lcd_touch_point_data_t last[5];
    static uint8_t last_count;
    int64_t age = esp_timer_get_time() - s_tp_last_us;
    bool fresh = s_tp_seq != seen_seq && age < 200000;
    seen_seq = s_tp_seq;
    if (fresh && s_tp_report == MUSE_LCD_REPORT_NEW) {
        last_count = s_tp_count < max_count ? s_tp_count : max_count;
        memcpy(last, s_tp_pts, last_count * sizeof(*points));
        muse_input_touch_read_failed(false);
    } else if (age >= 200000) {
        muse_input_touch_read_failed(true);   /* poll task stalled: no read */
    }
    *count = last_count < max_count ? last_count : max_count;
    memcpy(points, last, *count * sizeof(*points));
    return ESP_OK;
}

static lv_display_t *display_start(lv_indev_t **touch)
{
    esp_lv_adapter_config_t cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    cfg.task_core_id = MUSE_UI_CORE;
    cfg.task_priority = MUSE_UI_PRIORITY;
    cfg.task_stack_size = 32 * 1024;

    /* The BSP probes the panel revision, powers the DSI PHY and creates the
     * panel with CONFIG_BSP_LCD_DPI_BUFFER_NUMS frame buffers. 965 Mbps
     * lanes suit all three revisions (the ST7121 wants 965, not the BSP's
     * 1000 default). phy_clk_src 0 lets IDF pick the PHY reference for the
     * silicon (v1.x here), as on the Waveshare P4 4.3. */
    const bsp_display_config_t disp_cfg = {
        .dsi_bus = {
            .phy_clk_src = 0,
            .lane_bit_rate_mbps = 965,
        },
    };
    bsp_lcd_handles_t handles;
    if (esp_lv_adapter_init(&cfg) != ESP_OK || bsp_display_new_with_handles(&disp_cfg, &handles) != ESP_OK) {
        return NULL;
    }
    s_panel = handles.panel;
    if (esp_lcd_panel_disp_on_off(s_panel, true) != ESP_OK) {
        ESP_LOGE(TAG, "panel on failed");
        return NULL;
    }

    /* Landscape on a portrait panel: 90-degree rotation needs a tearing
     * mode (NONE forbids rotation) and three frame buffers. */
    esp_lv_adapter_display_config_t dc = ESP_LV_ADAPTER_DISPLAY_MIPI_DEFAULT_CONFIG(
        s_panel, NULL, BSP_LCD_H_RES, BSP_LCD_V_RES, ESP_LV_ADAPTER_ROTATE_90);
    dc.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_DOUBLE_PARTIAL;
    lv_display_t *disp = esp_lv_adapter_register_display(&dc);
    const esp_lv_adapter_draw_bitmap_callbacks_t draw = { .custom_draw_bitmap = muse_adapter_draw_bitmap };
    if (!disp || esp_lv_adapter_set_draw_bitmap_callbacks(disp, &draw, NULL) != ESP_OK) {
        return NULL;
    }

    const bsp_touch_config_t tc = { 0 };
    esp_lcd_touch_handle_t tp;
    if (bsp_touch_new(&tc, &tp) != ESP_OK) {
        return NULL;
    }
    /* Poll it, as on the other boards: a failed read is no lift. The GT911
     * revision's INT is held low by the BSP, and polling suits both. */
    tp->config.int_gpio_num = GPIO_NUM_NC;
    s_tp_poll = tp;
    xTaskCreatePinnedToCore(tab5_touch_poll_task, "tab5_touch", 4096, NULL, 4, NULL, 0);
    esp_lv_adapter_touch_config_t ic = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, tp);
    ic.callbacks.custom_touch_read = tab5_touch_read;
    *touch = esp_lv_adapter_register_touch(&ic);
    return *touch && esp_lv_adapter_start() == ESP_OK ? disp : NULL;
}

static bool display_lock(int timeout_ms)
{
    return esp_lv_adapter_lock(timeout_ms) == ESP_OK;
}

static void set_brightness(int pct)
{
    s_brightness = pct;
    bsp_display_brightness_set(pct);
}

static void panel_sleep(bool sleep)
{
    esp_err_t err = esp_lcd_panel_disp_sleep(s_panel, sleep);   /* SLPIN/SLPOUT */
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "panel %s: %s", sleep ? "sleep" : "wake", esp_err_to_name(err));
    }
}

static esp_err_t audio_init(esp_codec_dev_handle_t *spk, esp_codec_dev_handle_t *mic)
{
    /* Muse records two slots; the BSP's no-argument default is mono 48 kHz. */
    const i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MUSE_AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BSP_I2S_MCLK,
            .bclk = BSP_I2S_SCLK,
            .ws = BSP_I2S_LCLK,
            .dout = BSP_I2S_DOUT,
            .din = BSP_I2S_DSIN,
        },
    };
    ESP_RETURN_ON_ERROR(bsp_audio_init(&cfg), TAG, "duplex audio init");
    *spk = bsp_audio_codec_speaker_init();     /* ES8388, DAC mode */
    *mic = bsp_audio_codec_microphone_init();  /* ES7210 */
    return *spk && *mic ? ESP_OK : ESP_FAIL;
}

static void audio_power(bool on)
{
    /* The speaker amp's enable is expander 0x43 P1, behind the BSP feature. */
    bsp_feature_enable(BSP_FEATURE_SPEAKER, on);
}

static void set_mic_gain(esp_codec_dev_handle_t mic, int db)
{
    /* ES7210 PGA steps are 3 dB; snap so the UI shows what's applied. */
    db = (db / 3) * 3;
    /* esp_codec_dev rounds 33 dB down to 30; the next real step up is 34.5. */
    esp_codec_dev_set_in_gain(mic, db == 33 ? 34.5f : (float)db);
}

static unsigned poll_buttons(void)
{
    /* No key reaches the P4: the power button is the PMS150G's. Talking,
     * pairing confirmation and menu input are all on-screen. */
    return 0;
}

/* 2S LiPo (NP-F550): percent from resting voltage, piecewise. */
static int battery_pct_from_mv(int mv)
{
    static const struct { int mv, pct; } curve[] = {
        { 6000, 0 }, { 6400, 5 }, { 6800, 15 }, { 7200, 35 },
        { 7600, 60 }, { 8000, 85 }, { 8400, 100 },
    };
    if (mv <= curve[0].mv) return 0;
    for (size_t i = 1; i < sizeof(curve) / sizeof(curve[0]); i++) {
        if (mv <= curve[i].mv) {
            int span_mv = curve[i].mv - curve[i - 1].mv;
            int span_pct = curve[i].pct - curve[i - 1].pct;
            return curve[i - 1].pct + (mv - curve[i - 1].mv) * span_pct / span_mv;
        }
    }
    return 100;
}

static esp_err_t read_power(muse_power_t *out)
{
    int mv = ina226_bus_mv();
    ESP_RETURN_ON_FALSE(mv >= 0, ESP_ERR_INVALID_STATE, TAG, "ina226");
    out->battery_mv = mv;

    uint16_t raw_current;
    if (ina226_read(INA226_REG_CURRENT, &raw_current) == ESP_OK) {
        /* The gauge reads positive while discharging; Muse counts the
         * other way. The calibrated LSB is 100 uA, Muse's unit. */
        out->current_100ua = -(int)(int16_t)raw_current;
        out->has_current = true;
    }

    /* IP2326 CHG_STAT on expander 0x44 P6: low while charging. */
    bool chg_stat_low = false;
    esp_io_expander_handle_t exp = bsp_io_expander1_init();
    if (exp && esp_io_expander_set_dir(exp, EXP1_CHG_STAT, IO_EXPANDER_INPUT) == ESP_OK) {
        uint32_t level = 0;
        if (esp_io_expander_get_level(exp, EXP1_CHG_STAT, &level) == ESP_OK) {
            chg_stat_low = (level & EXP1_CHG_STAT) == 0;
        }
    }

    bool charging_now = chg_stat_low || (out->has_current && out->current_100ua > 0);
    out->charging = charging_now;
    out->usb = charging_now;
    if (mv < 4000) {
        out->battery_pct = -1;     /* no battery in the bay */
        out->battery_mv = 0;
        return ESP_OK;
    }
    out->battery_pct = battery_pct_from_mv(mv);
    return ESP_OK;
}

static esp_err_t power_off(void)
{
    /* A pulse on expander 0x44 P4 asks the PMS150G to cut power. */
    bsp_display_backlight_off();
    esp_err_t err = exp1_set(EXP1_POWER_OFF, 1);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(200));
        exp1_set(EXP1_POWER_OFF, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
        err = ESP_FAIL;   /* still running */
    }
    /* Light the screen again for the error: the UI won't, its brightness is unchanged. */
    bsp_display_brightness_set(s_brightness);
    return err;
}

static const muse_board_t s_board = {
    .name = "M5Stack Tab5",
    .width = TAB5_W,
    .height = TAB5_H,
    .round = false,
    .touch = true,
    .touch_talk = true,         /* the screen's microphone; no talk key */
    .pairing_on_screen = true,  /* pairing confirms on-screen, not by a talk press */
    .talk_hint = { LV_ALIGN_BOTTOM_RIGHT, -24, -24 },   /* clear of the speaker circle, top-left */
    .diagonal_in = 5.0f,
    .panel_w_mm = 110.0,        /* derived from the 5" diagonal at 1280:720 */
    .frame_ms = 40,
    .init = init,
    .safe_key = safe_key,
    .safe_display_off = safe_display_off,
    .display_start = display_start,
    .display_lock = display_lock,
    .display_unlock = esp_lv_adapter_unlock,
    .set_brightness = set_brightness,
    .panel_sleep = panel_sleep,
    .audio_init = audio_init,
    .mic_slot = -1,             /* two mics, one on each slot */
    .set_mic_gain = set_mic_gain,
    .audio_power = audio_power,
    .poll_buttons = poll_buttons,
    .read_power = read_power,
    .charged = MUSE_CHARGED_PERCENT,    /* CHG_STAT's done state is unverified */
    .power_off = power_off,
    /* Low-battery shutdown: 6.2 V on the 2S pack (3.1 V per cell), above
     * the IP2326's own cutoff. Unmeasured: devices/m5stack-tab5.md. */
    .battery_shutdown_mv = 6200,
};

const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
