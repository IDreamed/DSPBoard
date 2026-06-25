/*
 * st7789_c.c
 *
 * RP2040 + MicroPython + LVGL v9 + ST7789 SPI display driver
 *
 * Usage from Python:
 *
 *   import lvgl as lv
 *   import st7789_c
 *   import time
 *
 *   lv.init()
 *   st7789_c.init(320, 240)     # or st7789_c.init()
 *
 *   scr = lv.obj()
 *   label = lv.label(scr)
 *   label.set_text("Hello ST7789 C DMA")
 *   label.center()
 *   lv.screen_load(scr)
 *
 *   while True:
 *       lv.tick_inc(5)
 *       lv.timer_handler()
 *       time.sleep_ms(5)
 *
 * Optional direct hardware test:
 *
 *   st7789_c.fill(0xF800)       # red, RGB565
 *
 * Notes:
 * - This file assumes LVGL v9 API: lv_display_create, lv_display_set_buffers, etc.
 * - This driver uses 8-bit SPI + 8-bit DMA to avoid RGB565/SPI frame-size mismatch.
 * - RGB565 bytes are swapped in flush_cb before sending to ST7789.
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "py/obj.h"
#include "py/runtime.h"
#include "py/mphal.h"

#include "hardware/spi.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"

#include "lvgl.h"

/* -------------------------------------------------------------------------- */
/* User configuration                                                          */
/* -------------------------------------------------------------------------- */

/*
 * Your current wiring:
 *   SPI0 SCK  = GPIO18
 *   SPI0 MOSI = GPIO19
 *   CS        = GPIO0
 *   BL        = GPIO1
 *   RST       = GPIO20
 *   DC        = GPIO21
 *
 * If your board is different, change these defines first.
 */
#define ST7789_SPI_PORT        spi0
#define ST7789_PIN_SCK         18
#define ST7789_PIN_MOSI        19
#define ST7789_PIN_CS          0
#define ST7789_PIN_BL          1
#define ST7789_PIN_RST         20
#define ST7789_PIN_DC          21

/*
 * SPI frequency.
 * 62.5 MHz is common on RP2040 when clk_sys is 125 MHz.
 * If your screen is unstable, reduce to 40000000 or 24000000 first.
 */
#define ST7789_SPI_BAUDRATE    62500000u

/*
 * Max display size supported by the static LVGL draw buffer.
 * For 320x240 landscape ST7789, keep 320.
 */
#define ST7789_MAX_HOR_RES     320
#define ST7789_DEFAULT_HOR_RES 320
#define ST7789_DEFAULT_VER_RES 240

/*
 * LVGL partial render buffer height.
 * RAM cost = ST7789_MAX_HOR_RES * ST7789_BUF_LINES * 2 bytes.
 * 320 * 40 * 2 = 25.6 KB
 */
#define ST7789_BUF_LINES       40

/*
 * Some ST7789 modules need offsets, especially 240x240 / 240x135 / 135x240 panels.
 * For normal 320x240 landscape with your previous code, keep 0.
 */
#define ST7789_X_OFFSET        0
#define ST7789_Y_OFFSET        0

/*
 * Your old code used 0x70 for 270-degree landscape.
 * If the image is mirrored/rotated, change this value:
 *   0x00 normal
 *   0x60 often landscape
 *   0x70 your previous setting
 *   Add 0x08 if red/blue are swapped by MADCTL BGR bit.
 */
#define ST7789_MADCTL_VALUE    0x70

/*
 * Many ST7789 IPS panels need display inversion on.
 * If colors look strange or the screen is washed out, try changing this to 0.
 */
#define ST7789_INVERSION_ON    1

/* -------------------------------------------------------------------------- */
/* Internal state                                                              */
/* -------------------------------------------------------------------------- */

static spi_inst_t *s_spi = ST7789_SPI_PORT;
static int s_dma_chan = -1;
static lv_display_t *s_disp = NULL;
static int s_hor_res = ST7789_DEFAULT_HOR_RES;
static int s_ver_res = ST7789_DEFAULT_VER_RES;

/* LVGL draw buffer: one partial buffer, static to avoid RP2 C heap issues. */
static uint8_t s_draw_buf[ST7789_MAX_HOR_RES * ST7789_BUF_LINES * 2]
    __attribute__((aligned(4)));

/* Direct fill test line buffer. */
static uint8_t s_line_buf[ST7789_MAX_HOR_RES * 2]
    __attribute__((aligned(4)));

/* -------------------------------------------------------------------------- */
/* Low-level helpers                                                           */
/* -------------------------------------------------------------------------- */

static inline void st7789_cs_select(void) {
    gpio_put(ST7789_PIN_CS, 0);
}

static inline void st7789_cs_deselect(void) {
    while (spi_is_busy(s_spi)) {
        tight_loop_contents();
    }
    gpio_put(ST7789_PIN_CS, 1);
}

static void st7789_write_cmd(uint8_t cmd) {
    gpio_put(ST7789_PIN_DC, 0);
    st7789_cs_select();
    spi_write_blocking(s_spi, &cmd, 1);
    st7789_cs_deselect();
}

static void st7789_write_data_blocking(const uint8_t *data, size_t len) {
    if (len == 0) {
        return;
    }

    gpio_put(ST7789_PIN_DC, 1);
    st7789_cs_select();
    spi_write_blocking(s_spi, data, len);
    st7789_cs_deselect();
}

static void st7789_write_cmd_data(uint8_t cmd, const uint8_t *data, size_t len) {
    st7789_write_cmd(cmd);
    st7789_write_data_blocking(data, len);
}

static void st7789_write_data_dma(const uint8_t *data, uint32_t len_bytes) {
    if (len_bytes == 0) {
        return;
    }

    if (s_dma_chan < 0) {
        /* Fallback: useful if DMA allocation failed for any reason. */
        st7789_write_data_blocking(data, len_bytes);
        return;
    }

    gpio_put(ST7789_PIN_DC, 1);
    st7789_cs_select();

    dma_channel_config cfg = dma_channel_get_default_config(s_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, spi_get_dreq(s_spi, true));

    dma_channel_configure(
        s_dma_chan,
        &cfg,
        &spi_get_hw(s_spi)->dr,
        data,
        len_bytes,
        true
    );

    dma_channel_wait_for_finish_blocking(s_dma_chan);

    /*
     * DMA finished means bytes have been moved to the SPI FIFO/DR.
     * The SPI peripheral might still be shifting the final bytes out.
     */
    while (spi_is_busy(s_spi)) {
        tight_loop_contents();
    }

    gpio_put(ST7789_PIN_CS, 1);
}

static void st7789_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2) {
    x1 += ST7789_X_OFFSET;
    x2 += ST7789_X_OFFSET;
    y1 += ST7789_Y_OFFSET;
    y2 += ST7789_Y_OFFSET;

    uint8_t data[4];

    /* CASET: column address set */
    data[0] = (uint8_t)(x1 >> 8);
    data[1] = (uint8_t)(x1 & 0xff);
    data[2] = (uint8_t)(x2 >> 8);
    data[3] = (uint8_t)(x2 & 0xff);
    st7789_write_cmd_data(0x2A, data, 4);

    /* RASET: row address set */
    data[0] = (uint8_t)(y1 >> 8);
    data[1] = (uint8_t)(y1 & 0xff);
    data[2] = (uint8_t)(y2 >> 8);
    data[3] = (uint8_t)(y2 & 0xff);
    st7789_write_cmd_data(0x2B, data, 4);

    /* RAMWR: memory write */
    st7789_write_cmd(0x2C);
}

/*
 * LVGL RGB565 is commonly little-endian in memory on RP2040.
 * ST7789 over 8-bit SPI expects high byte then low byte.
 * This swaps each pixel in place.
 */
static void rgb565_swap_bytes(uint8_t *buf, uint32_t pixel_count) {
    for (uint32_t i = 0; i < pixel_count; i++) {
        uint8_t tmp = buf[2 * i];
        buf[2 * i] = buf[2 * i + 1];
        buf[2 * i + 1] = tmp;
    }
}

/* -------------------------------------------------------------------------- */
/* Hardware init                                                               */
/* -------------------------------------------------------------------------- */

static void st7789_gpio_spi_init(void) {
    spi_init(s_spi, ST7789_SPI_BAUDRATE);

    gpio_set_function(ST7789_PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(ST7789_PIN_MOSI, GPIO_FUNC_SPI);

    /*
     * Use 8-bit SPI.
     * Pixel transfer is done as bytes through DMA_SIZE_8.
     */
    spi_set_format(
        s_spi,
        8,
        SPI_CPOL_0,
        SPI_CPHA_0,
        SPI_MSB_FIRST
    );

    gpio_init(ST7789_PIN_CS);
    gpio_set_dir(ST7789_PIN_CS, GPIO_OUT);
    gpio_put(ST7789_PIN_CS, 1);

    gpio_init(ST7789_PIN_DC);
    gpio_set_dir(ST7789_PIN_DC, GPIO_OUT);
    gpio_put(ST7789_PIN_DC, 1);

    gpio_init(ST7789_PIN_RST);
    gpio_set_dir(ST7789_PIN_RST, GPIO_OUT);
    gpio_put(ST7789_PIN_RST, 1);

    gpio_init(ST7789_PIN_BL);
    gpio_set_dir(ST7789_PIN_BL, GPIO_OUT);
    gpio_put(ST7789_PIN_BL, 0);
}

static void st7789_panel_reset(void) {
    gpio_put(ST7789_PIN_RST, 1);
    mp_hal_delay_ms(10);
    gpio_put(ST7789_PIN_RST, 0);
    mp_hal_delay_ms(20);
    gpio_put(ST7789_PIN_RST, 1);
    mp_hal_delay_ms(120);
}

static void st7789_panel_init(void) {
    st7789_panel_reset();

    /* Software reset */
    st7789_write_cmd(0x01);
    mp_hal_delay_ms(150);

    /* Sleep out */
    st7789_write_cmd(0x11);
    mp_hal_delay_ms(120);

    /* MADCTL: orientation / RGB-BGR order */
    uint8_t madctl = ST7789_MADCTL_VALUE;
    st7789_write_cmd_data(0x36, &madctl, 1);

    /*
     * COLMOD: 16-bit/pixel.
     * 0x55 is the common ST7789 16-bit RGB565 setting.
     */
    uint8_t colmod = 0x55;
    st7789_write_cmd_data(0x3A, &colmod, 1);
    mp_hal_delay_ms(10);

#if ST7789_INVERSION_ON
    st7789_write_cmd(0x21);  /* INVON */
#else
    st7789_write_cmd(0x20);  /* INVOFF */
#endif

    /* Normal display mode on */
    st7789_write_cmd(0x13);
    mp_hal_delay_ms(10);

    /* Display on */
    st7789_write_cmd(0x29);
    mp_hal_delay_ms(120);

    /* Backlight on */
    gpio_put(ST7789_PIN_BL, 1);
}

/* -------------------------------------------------------------------------- */
/* LVGL flush callback                                                         */
/* -------------------------------------------------------------------------- */

static void st7789_lvgl_flush_cb(lv_display_t *display, const lv_area_t *area, uint8_t *px_map) {
    int32_t x1 = area->x1;
    int32_t y1 = area->y1;
    int32_t x2 = area->x2;
    int32_t y2 = area->y2;

    if (x2 < 0 || y2 < 0 || x1 >= s_hor_res || y1 >= s_ver_res) {
        lv_display_flush_ready(display);
        return;
    }

    if (x1 < 0) {
        x1 = 0;
    }
    if (y1 < 0) {
        y1 = 0;
    }
    if (x2 >= s_hor_res) {
        x2 = s_hor_res - 1;
    }
    if (y2 >= s_ver_res) {
        y2 = s_ver_res - 1;
    }

    uint32_t w = (uint32_t)(x2 - x1 + 1);
    uint32_t h = (uint32_t)(y2 - y1 + 1);
    uint32_t pixel_count = w * h;
    uint32_t byte_count = pixel_count * 2;

    /*
     * Swap RGB565 byte order for 8-bit SPI ST7789.
     * If you later set LV_COLOR_FORMAT_RGB565_SWAPPED in LVGL v9.5+,
     * remove this swap.
     */
    rgb565_swap_bytes(px_map, pixel_count);

    st7789_set_window((uint16_t)x1, (uint16_t)y1, (uint16_t)x2, (uint16_t)y2);
    st7789_write_data_dma(px_map, byte_count);

    lv_display_flush_ready(display);
}

/* -------------------------------------------------------------------------- */
/* Python-visible functions                                                    */
/* -------------------------------------------------------------------------- */

/*
 * st7789_c.init()
 * st7789_c.init(width, height)
 *
 * Important:
 *   Call lv.init() in Python before this function.
 */
static mp_obj_t st7789_c_init(size_t n_args, const mp_obj_t *args) {
    int hor_res = ST7789_DEFAULT_HOR_RES;
    int ver_res = ST7789_DEFAULT_VER_RES;

    if (n_args == 2) {
        hor_res = mp_obj_get_int(args[0]);
        ver_res = mp_obj_get_int(args[1]);
    }

    if (hor_res <= 0 || ver_res <= 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid display resolution"));
    }

    if (hor_res > ST7789_MAX_HOR_RES) {
        mp_raise_ValueError(MP_ERROR_TEXT("hor_res exceeds ST7789_MAX_HOR_RES"));
    }

    s_hor_res = hor_res;
    s_ver_res = ver_res;

    st7789_gpio_spi_init();

    if (s_dma_chan < 0) {
        s_dma_chan = dma_claim_unused_channel(true);
    }

    st7789_panel_init();

    /*
     * Create and register LVGL display.
     * Do not return lv_display_t* to Python. It is not a MicroPython object.
     */
    s_disp = lv_display_create(s_hor_res, s_ver_res);
    if (s_disp == NULL) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("lv_display_create failed"));
    }

    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);

    lv_display_set_buffers(
        s_disp,
        s_draw_buf,
        NULL,
        (uint32_t)(s_hor_res * ST7789_BUF_LINES * 2),
        LV_DISPLAY_RENDER_MODE_PARTIAL
    );

    lv_display_set_flush_cb(s_disp, st7789_lvgl_flush_cb);
    lv_display_set_default(s_disp);

    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(st7789_c_init_obj, 0, 2, st7789_c_init);

/*
 * st7789_c.fill(rgb565)
 *
 * Direct hardware test. This bypasses LVGL rendering.
 * Example:
 *   st7789_c.fill(0xF800)  # red
 *   st7789_c.fill(0x07E0)  # green
 *   st7789_c.fill(0x001F)  # blue
 */
static mp_obj_t st7789_c_fill(mp_obj_t color_obj) {
    uint16_t color = (uint16_t)mp_obj_get_int(color_obj);

    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xff);

    for (int i = 0; i < s_hor_res; i++) {
        s_line_buf[2 * i] = hi;
        s_line_buf[2 * i + 1] = lo;
    }

    st7789_set_window(0, 0, (uint16_t)(s_hor_res - 1), (uint16_t)(s_ver_res - 1));

    for (int y = 0; y < s_ver_res; y++) {
        st7789_write_data_dma(s_line_buf, (uint32_t)(s_hor_res * 2));
    }

    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(st7789_c_fill_obj, st7789_c_fill);

/*
 * st7789_c.backlight(value)
 * value: 0/1 or False/True
 */
static mp_obj_t st7789_c_backlight(mp_obj_t value_obj) {
    int value = mp_obj_is_true(value_obj) ? 1 : 0;
    gpio_put(ST7789_PIN_BL, value);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(st7789_c_backlight_obj, st7789_c_backlight);

/* -------------------------------------------------------------------------- */
/* Module definition                                                           */
/* -------------------------------------------------------------------------- */

static const mp_rom_map_elem_t st7789_c_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),    MP_ROM_QSTR(MP_QSTR_st7789_c) },
    { MP_ROM_QSTR(MP_QSTR_init),        MP_ROM_PTR(&st7789_c_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_fill),        MP_ROM_PTR(&st7789_c_fill_obj) },
    { MP_ROM_QSTR(MP_QSTR_backlight),   MP_ROM_PTR(&st7789_c_backlight_obj) },
};

static MP_DEFINE_CONST_DICT(st7789_c_module_globals, st7789_c_module_globals_table);

const mp_obj_module_t mp_module_st7789_c = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&st7789_c_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_st7789_c, mp_module_st7789_c);





import lvgl as lv
import st7789_c
import time


lv.init()
st7789_c.init(320, 240)

scr = lv.obj()
scr.set_style_bg_color(lv.color_hex(0x000000), 0)

label = lv.label(scr)
label.set_text("中文字体测试\n雨下整夜，我的爱溢出就像雨水\n窗台蝴蝶")
label.set_width(300)
label.set_style_text_color(lv.color_hex(0xFFFFFF), 0)
label.set_style_text_align(lv.TEXT_ALIGN.CENTER, 0)
label.center()

lv.screen_load(scr)

while True:
    lv.tick_inc(5)
    lv.timer_handler()
    time.sleep_ms(5)