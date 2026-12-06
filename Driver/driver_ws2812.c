#include "driver_ws2812.h"

#include "bsp_delay.h"
#include "bsp_ws2812.h"

#include <string.h>

#define WS2812_POWER_ON_SETTLE_MS   2U
#define WS2812_WAIT_IDLE_TIMEOUT_US 3000U

/*
 * 波形由 bsp_ws2812 产生（TIM8 比较事件 + DMA2 写 GPIO BSRR），一次只刷新一条灯带，
 * 因此两条灯带共用一个波形缓冲区：每个数据 bit 占一个 uint32_t（BSRR 字）。
 */
#define WS2812_MAX_LED_COUNT \
    ((WS2812_STRIP_1_LED_COUNT > WS2812_STRIP_2_LED_COUNT) ? WS2812_STRIP_1_LED_COUNT : WS2812_STRIP_2_LED_COUNT)
#define WS2812_WAVE_WORDS           (WS2812_MAX_LED_COUNT * WS2812_BITS_PER_LED)

typedef struct {
    bsp_ws2812_lane_t lane;
    uint16_t led_count;
    ws2812_rgb_t *pixel_buf;
} ws2812_ctx_t;

static ws2812_rgb_t s_strip_1_pixels[WS2812_STRIP_1_LED_COUNT];
static ws2812_rgb_t s_strip_2_pixels[WS2812_STRIP_2_LED_COUNT];

static uint32_t s_wave_words[WS2812_WAVE_WORDS];

static ws2812_ctx_t s_ws2812_ctx[WS2812_STRIP_MAX] = {
    [WS2812_STRIP_1] = {
        .lane = BSP_WS2812_LANE_1,
        .led_count = WS2812_STRIP_1_LED_COUNT,
        .pixel_buf = s_strip_1_pixels
    },
    [WS2812_STRIP_2] = {
        .lane = BSP_WS2812_LANE_2,
        .led_count = WS2812_STRIP_2_LED_COUNT,
        .pixel_buf = s_strip_2_pixels
    }
};

static ws2812_init_status_t s_ws2812_last_init_status = WS2812_INIT_STATUS_OK;

static bool prv_ws2812_strip_is_valid(ws2812_strip_t strip)
{
    return strip < WS2812_STRIP_MAX;
}

static ws2812_ctx_t *prv_ws2812_get_ctx(ws2812_strip_t strip)
{
    if (!prv_ws2812_strip_is_valid(strip)) {
        return NULL;
    }

    return &s_ws2812_ctx[strip];
}

/* 单一波形引擎：任一灯带在发送（含复位间隔）即视为全部忙 */
static bool prv_ws2812_any_strip_busy(void)
{
    return bsp_ws2812_is_busy();
}

static void prv_ws2812_abort_all(void)
{
    bsp_ws2812_abort();
}

static void prv_ws2812_poll_all(void)
{
    bsp_ws2812_poll();
}

static bool prv_ws2812_wait_all_idle(uint32_t timeout_us)
{
    uint32_t elapsed_us = 0U;

    while (prv_ws2812_any_strip_busy()) {
        /*
         * Init runs before the scheduler. Polling the DMA status here makes
         * completion independent from whether the DMA IRQ has already fired.
         */
        prv_ws2812_poll_all();
        if (!prv_ws2812_any_strip_busy()) {
            return true;
        }

        if (elapsed_us >= timeout_us) {
            prv_ws2812_abort_all();
            return false;
        }

        bsp_delay_us(1U);
        elapsed_us++;
    }

    return true;
}

/* 按 WS2812 的 GRB 顺序编码到共享缓冲区，返回数据字个数；复位间隔由 bsp_ws2812 负责 */
static uint16_t prv_ws2812_encode_strip(const ws2812_ctx_t *ctx)
{
    uint16_t i;
    uint32_t *buf;

    if (ctx == NULL) {
        return 0U;
    }

    buf = s_wave_words;
    for (i = 0U; i < ctx->led_count; i++) {
        buf = bsp_ws2812_encode_byte(ctx->lane, buf, ctx->pixel_buf[i].g);
        buf = bsp_ws2812_encode_byte(ctx->lane, buf, ctx->pixel_buf[i].r);
        buf = bsp_ws2812_encode_byte(ctx->lane, buf, ctx->pixel_buf[i].b);
    }

    return (uint16_t)(buf - s_wave_words);
}

bool Driver_WS2812_Init(void)
{
    uint8_t i;
    ws2812_rgb_t power_on_color = WS2812_POWER_ON_COLOR;

    s_ws2812_last_init_status = WS2812_INIT_STATUS_OK;

    if (!bsp_ws2812_init()) {
        s_ws2812_last_init_status = WS2812_INIT_STATUS_INVALID_CONFIG;
        return false;
    }
    memset(s_wave_words, 0, sizeof(s_wave_words));

    for (i = 0U; i < WS2812_STRIP_MAX; i++) {
        ws2812_ctx_t *ctx = &s_ws2812_ctx[i];

        if ((ctx->led_count == 0U) || (ctx->led_count > WS2812_MAX_LED_COUNT) ||
            (ctx->lane >= BSP_WS2812_LANE_MAX)) {
            s_ws2812_last_init_status = WS2812_INIT_STATUS_INVALID_CONFIG;
            return false;
        }

        Driver_WS2812_SetAllRGB((ws2812_strip_t)i, power_on_color.r, power_on_color.g, power_on_color.b);
    }

    bsp_delay_ms(WS2812_POWER_ON_SETTLE_MS);

    for (i = 0U; i < WS2812_STRIP_MAX; i++) {
        if (!Driver_WS2812_Refresh((ws2812_strip_t)i)) {
            s_ws2812_last_init_status = WS2812_INIT_STATUS_REFRESH_FAILED;
            return false;
        }

        if (!prv_ws2812_wait_all_idle(WS2812_WAIT_IDLE_TIMEOUT_US)) {
            s_ws2812_last_init_status = WS2812_INIT_STATUS_WAIT_IDLE_TIMEOUT;
            return false;
        }
    }

    return true;
}

ws2812_init_status_t Driver_WS2812_GetLastInitStatus(void)
{
    return s_ws2812_last_init_status;
}

const char *Driver_WS2812_InitStatusString(ws2812_init_status_t status)
{
    switch (status) {
    case WS2812_INIT_STATUS_OK:
        return "OK";
    case WS2812_INIT_STATUS_INVALID_CONFIG:
        return "INVALID_CONFIG";
    case WS2812_INIT_STATUS_REFRESH_FAILED:
        return "REFRESH_FAILED";
    case WS2812_INIT_STATUS_WAIT_IDLE_TIMEOUT:
        return "WAIT_IDLE_TIMEOUT";
    default:
        return "UNKNOWN";
    }
}

uint16_t Driver_WS2812_GetLedCount(ws2812_strip_t strip)
{
    ws2812_ctx_t *ctx = prv_ws2812_get_ctx(strip);

    if (ctx == NULL) {
        return 0U;
    }

    return ctx->led_count;
}

bool Driver_WS2812_IsBusy(ws2812_strip_t strip)
{
    if (prv_ws2812_get_ctx(strip) == NULL) {
        return false;
    }

    prv_ws2812_poll_all();
    return prv_ws2812_any_strip_busy();
}

bool Driver_WS2812_SetPixelRGB(ws2812_strip_t strip, uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    ws2812_ctx_t *ctx = prv_ws2812_get_ctx(strip);

    if ((ctx == NULL) || (index >= ctx->led_count)) {
        return false;
    }

    ctx->pixel_buf[index].r = r;
    ctx->pixel_buf[index].g = g;
    ctx->pixel_buf[index].b = b;
    return true;
}

bool Driver_WS2812_SetPixel(ws2812_strip_t strip, uint16_t index, ws2812_rgb_t color)
{
    return Driver_WS2812_SetPixelRGB(strip, index, color.r, color.g, color.b);
}

void Driver_WS2812_SetAllRGB(ws2812_strip_t strip, uint8_t r, uint8_t g, uint8_t b)
{
    ws2812_ctx_t *ctx = prv_ws2812_get_ctx(strip);
    uint16_t i;

    if (ctx == NULL) {
        return;
    }

    for (i = 0U; i < ctx->led_count; i++) {
        ctx->pixel_buf[i].r = r;
        ctx->pixel_buf[i].g = g;
        ctx->pixel_buf[i].b = b;
    }
}

void Driver_WS2812_SetAllStripsRGB(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t i;

    for (i = 0U; i < WS2812_STRIP_MAX; i++) {
        Driver_WS2812_SetAllRGB((ws2812_strip_t)i, r, g, b);
    }
}

void Driver_WS2812_Clear(ws2812_strip_t strip)
{
    Driver_WS2812_SetAllRGB(strip, 0U, 0U, 0U);
}

void Driver_WS2812_ClearAll(void)
{
    Driver_WS2812_Clear(WS2812_STRIP_1);
    Driver_WS2812_Clear(WS2812_STRIP_2);
}

bool Driver_WS2812_Refresh(ws2812_strip_t strip)
{
    ws2812_ctx_t *ctx = prv_ws2812_get_ctx(strip);

    if (ctx == NULL) {
        return false;
    }

    prv_ws2812_poll_all();
    if (prv_ws2812_any_strip_busy()) {
        return false;
    }

    return bsp_ws2812_start(ctx->lane, s_wave_words, prv_ws2812_encode_strip(ctx));
}

bool Driver_WS2812_RefreshBlocking(ws2812_strip_t strip, uint32_t timeout_us)
{
    if (!Driver_WS2812_Refresh(strip)) {
        return false;
    }

    return prv_ws2812_wait_all_idle(timeout_us);
}

bool Driver_WS2812_ApplySolidColorAll(ws2812_rgb_t color, uint32_t timeout_us)
{
    uint8_t i;

    Driver_WS2812_SetAllStripsRGB(color.r, color.g, color.b);

    for (i = 0U; i < WS2812_STRIP_MAX; i++) {
        if (!Driver_WS2812_RefreshBlocking((ws2812_strip_t)i, timeout_us)) {
            return false;
        }
    }

    return true;
}
