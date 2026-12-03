/* ESP32-S31 dual GC9A01, XiaoZhi board-local animation task.
 * Derived from the supplied standalone V2 renderer. */
#include "robot_eyes.h"
#include <stdatomic.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_gc9a01.h"

#define LCD_HOST SPI2_HOST
#define LCD_W 240
#define LCD_H 240
#define STRIPE 16
#define PIN_MOSI GPIO_NUM_44
#define PIN_SCLK GPIO_NUM_43
#define PIN_DC GPIO_NUM_47
#define PIN_CS1 GPIO_NUM_45
#define PIN_CS2 GPIO_NUM_46
#define PIN_RST1 GPIO_NUM_48
#define PIN_RST2 GPIO_NUM_49
#define PIN_BL1 GPIO_NUM_42
#define PIN_BL2 GPIO_NUM_38

#define SPI_CLOCK_HZ 10000000
#define LCD_INVERT true
#define LCD_SWAP_BYTES 1
/* Software rotation relative to the original, unrotated firmware. */
#define EYE1_ROTATION (-90)
#define EYE2_ROTATION (90)
#define EYE_COLOR 0x067F  /* cyan-blue, RGB565 */
#define BG_COLOR 0x0000
static const char *TAG = "ROBOT_EYES";
static DMA_ATTR uint16_t pixels[LCD_W * STRIPE];
static DMA_ATTR uint16_t rotated[LCD_W * STRIPE];
static SemaphoreHandle_t tx_done;
static esp_lcd_panel_handle_t eye1, eye2;
static atomic_int requested_mode = EYES_STARTING;
static atomic_int requested_emotion = 0;
static atomic_bool ready = false;
static bool started; /* SetupUI calls once, on the application task. */

/* LCD failures must not reboot the audio/network firmware. The LCD task
 * owns the bus exclusively. On failure retain its resources until reboot. */
static void eye_fail(esp_err_t err, const char *where) __attribute__((noreturn));
static void eye_fail(esp_err_t err, const char *where)
{
    atomic_store(&ready, false);
    ESP_LOGE(TAG, "Eyes disabled: %s: %s", where, esp_err_to_name(err));
    (void)gpio_set_level(PIN_BL1, 0);
    (void)gpio_set_level(PIN_BL2, 0);
    vTaskDelete(NULL);
    for (;;) { vTaskDelay(portMAX_DELAY); }
}
#define EYE_CHECK(expr) do { esp_err_t e_ = (expr); if (e_ != ESP_OK) eye_fail(e_, #expr); } while (0)

void robot_eyes_set_state(robot_eyes_state_t mode)
{
    int previous = atomic_exchange(&requested_mode, mode);
    if (previous != (int)mode) {
        if (mode == EYES_IDLE || mode == EYES_LISTENING || mode == EYES_STARTING)
            atomic_store(&requested_emotion, 0);
        ESP_LOGI(TAG, "Mode: %d", (int)mode);
    }
}

void robot_eyes_mark_thinking(void)
{
    int expected = EYES_LISTENING;
    if (atomic_compare_exchange_strong(&requested_mode, &expected, EYES_THINKING))
        ESP_LOGI(TAG, "Mode: thinking (STT received)");
}

bool robot_eyes_set_emotion(const char *name)
{
    if (!name) return false;
    int e = -1;
    if (!strcmp(name,"neutral")) e=0;
    else if (!strcmp(name,"happy") || !strcmp(name,"laughing") || !strcmp(name,"funny") || !strcmp(name,"loving") || !strcmp(name,"excited") || !strcmp(name,"confident") || !strcmp(name,"relaxed") || !strcmp(name,"winking") || !strcmp(name,"cool") || !strcmp(name,"delicious")) e=1;
    else if (!strcmp(name,"surprised") || !strcmp(name,"shocked") || !strcmp(name,"embarrassed") || !strcmp(name,"confused")) e=2;
    else if (!strcmp(name,"sleepy")) e=3;
    else if (!strcmp(name,"angry")) e=4;
    else if (!strcmp(name,"sad") || !strcmp(name,"crying") || !strcmp(name,"worried") || !strcmp(name,"fearful") || !strcmp(name,"disappointed") || !strcmp(name,"warning") || !strcmp(name,"cancel") || !strcmp(name,"cloud_off")) e=5;
    else if (!strcmp(name,"thinking")) { robot_eyes_mark_thinking(); e=0; }
    if (e < 0) return false;
    atomic_store(&requested_emotion,e);
    ESP_LOGI(TAG,"Emotion: %s -> %d",name,e);
    return atomic_load(&ready);
}

static bool color_done(esp_lcd_panel_io_handle_t io,
                       esp_lcd_panel_io_event_data_t *event, void *ctx)
{
    (void)io;
    (void)event;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)ctx, &woken);
    return woken == pdTRUE;
}

static uint16_t wire_color(uint16_t c)
{
#if LCD_SWAP_BYTES
    return (uint16_t)((c >> 8) | (c << 8));
#else
    return c;
#endif
}

static void draw_wait(esp_lcd_panel_handle_t panel,
                      int x, int y, int w, int h)
{
    /* Rotate the actual pixels AND the update rectangle. No MADCTL changes.
     * Positive angle = clockwise in screen coordinates (x right, y down).
     * Each stripe has the same pixel count after rotation. */
    int rotation = (panel == eye1) ? EYE1_ROTATION : EYE2_ROTATION;
    int rx = x, ry = y, rw = w, rh = h;
    const uint16_t* buffer = pixels;
    if (rotation == -90) {
        rx = y;
        ry = LCD_H - x - w;
        rw = h;
        rh = w;
        for (int j = 0; j < h; ++j)
            for (int i = 0; i < w; ++i)
                rotated[(w - 1 - i) * h + j] = pixels[j * w + i];
        buffer = rotated;
    } else if (rotation == 90) {
        rx = LCD_W - y - h;
        ry = x;
        rw = h;
        rh = w;
        for (int j = 0; j < h; ++j)
            for (int i = 0; i < w; ++i)
                rotated[i * h + (h - 1 - j)] = pixels[j * w + i];
        buffer = rotated;
    }
    EYE_CHECK(esp_lcd_panel_draw_bitmap(panel, rx, ry, rx + rw, ry + rh, buffer));
    /* Wait for actual DMA completion before touching the shared buffer. */
    if (xSemaphoreTake(tx_done, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGE(TAG, "LCD DMA timeout");
        EYE_CHECK(ESP_ERR_TIMEOUT);
    }
}

static esp_lcd_panel_handle_t init_eye(int cs, int rst)
{
    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg =
        GC9A01_PANEL_IO_SPI_CONFIG(cs, PIN_DC, color_done, tx_done);
    io_cfg.pclk_hz = SPI_CLOCK_HZ;
    io_cfg.trans_queue_depth = 1;
    EYE_CHECK(esp_lcd_new_panel_io_spi(
        (esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io));
    esp_lcd_panel_dev_config_t cfg = {
        .reset_gpio_num = rst,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    EYE_CHECK(esp_lcd_new_panel_gc9a01(io, &cfg, &panel));
    EYE_CHECK(esp_lcd_panel_reset(panel));
    EYE_CHECK(esp_lcd_panel_init(panel));
    EYE_CHECK(esp_lcd_panel_invert_color(panel, LCD_INVERT));
    EYE_CHECK(esp_lcd_panel_disp_on_off(panel, true));
    return panel;
}

static void clear_both(void)
{
    for (int i = 0; i < LCD_W * STRIPE; ++i) pixels[i] = wire_color(BG_COLOR);
    for (int y = 0; y < LCD_H; y += STRIPE) {
        draw_wait(eye1, 0, y, LCD_W, STRIPE);
        draw_wait(eye2, 0, y, LCD_W, STRIPE);
    }
}

/* All times below are milliseconds. Keep the proven 10 MHz SPI clock. */
#define FRAME_MS 100
#define BLINK_OPEN_MS 5200
#define BLINK_JITTER_MS 500
#define BLINK_CLOSE_MS 100
#define BLINK_HOLD_MS 100
#define BLINK_REOPEN_MS 200
#define MOVE_MS 300


/* Shape parameters: half-width, half-height, corner radius,
 * vertical curvature, mirrored tilt. All are in pixels. */
typedef struct { int w, h, r, curve, tilt; } shape_t;
typedef struct { int x, y; shape_t s; } pose_t;
typedef struct { int x0, y0, x1, y1; } rect_t;
static const shape_t shapes[] = {
    {65, 48, 34,  0,  0}, /* neutral */
    {65, 13, 13, 30,  0}, /* happy: upward arch */
    {49, 60, 40,  0,  0}, /* surprised */
    {65, 23, 19,  0,  0}, /* sleepy */
    {63, 32, 20,  0, 17}, /* angry */
    {59, 31, 23,  0,-15}, /* sad */
};



static int imin(int a, int b) { return a < b ? a : b; }
static int imax(int a, int b) { return a > b ? a : b; }
static int rand_between(int lo, int hi) { return lo + (int)(esp_random() % (uint32_t)(hi-lo+1)); }
static uint32_t clock_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static bool due(uint32_t now, uint32_t deadline) { return (int32_t)(now-deadline) >= 0; }
static int lerp(int a, int b, int k) { return a + (b-a)*k/1000; }
static int eased(uint32_t elapsed, uint32_t duration)
{
    if (elapsed >= duration) return 1000;
    int t = (int)(elapsed*1000/duration);
    return (int)((int64_t)t*t*(3000-2*t)/1000000);
}
static pose_t interpolate(pose_t a, pose_t b, int k)
{
    return (pose_t){lerp(a.x,b.x,k), lerp(a.y,b.y,k),
        {lerp(a.s.w,b.s.w,k),lerp(a.s.h,b.s.h,k),lerp(a.s.r,b.s.r,k),
         lerp(a.s.curve,b.s.curve,k),lerp(a.s.tilt,b.s.tilt,k)}};
}
static bool equal_pose(pose_t a, pose_t b)
{
    return a.x==b.x && a.y==b.y && a.s.w==b.s.w && a.s.h==b.s.h &&
           a.s.r==b.s.r && a.s.curve==b.s.curve && a.s.tilt==b.s.tilt;
}
static bool inside_shape(pose_t p, int x, int y, int eye_index)
{
    int dx = x - (120+p.x);
    if (abs(dx) > p.s.w) return false;
    int bend = p.s.curve*dx*dx/(p.s.w*p.s.w) - p.s.curve/2;
    int slope = p.s.tilt*dx/p.s.w * (eye_index == 0 ? 1 : -1);
    int dy = y - (120+p.y) - bend - slope;
    int ax = abs(dx), ay = abs(dy);
    if (ay > p.s.h) return false;
    int r = imin(p.s.r, imin(p.s.w,p.s.h));
    int u = imax(0, ax-(p.s.w-r));
    int v = imax(0, ay-(p.s.h-r));
    return u*u+v*v <= r*r;
}
static rect_t bounds(pose_t p)
{
    int h = p.s.h + abs(p.s.curve) + abs(p.s.tilt) + 2;
    return (rect_t){imax(0,120+p.x-p.s.w-2), imax(0,120+p.y-h),
        imin(LCD_W,120+p.x+p.s.w+3), imin(LCD_H,120+p.y+h+1)};
}
/* Redraw union of old and new bounds, so gaze movement leaves no ghost.
 * Align width to an even pixel count for 32-bit DMA alignment. */
static void draw_pose(pose_t old, pose_t cur)
{
    rect_t a=bounds(old), b=bounds(cur);
    int x0=imin(a.x0,b.x0), y0=imin(a.y0,b.y0);
    int x1=imax(a.x1,b.x1), y1=imax(a.y1,b.y1);
    x0 &= ~1; x1 = imin(LCD_W,(x1+1)&~1);
    int w=x1-x0;
    uint16_t fg=wire_color(EYE_COLOR), bg=wire_color(BG_COLOR);
    for (int y=y0; y<y1; y+=STRIPE) {
        int h=imin(STRIPE,y1-y);
        for (int j=0;j<h;++j) for (int i=0;i<w;++i)
            pixels[j*w+i]=inside_shape(cur,x0+i,y+j,0)?fg:bg;
        draw_wait(eye1,x0,y,w,h);
        if (cur.s.tilt != 0) {
            for (int j=0;j<h;++j) for (int i=0;i<w;++i)
                pixels[j*w+i]=inside_shape(cur,x0+i,y+j,1)?fg:bg;
        }
        draw_wait(eye2,x0,y,w,h);
    }
}

/* Independent blink, gaze and expression timelines. No multi-second
 * blocking delays: later the AI can change target expression at any time. */
static void eyes_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG,"XiaoZhi eyes starting");
    tx_done=xSemaphoreCreateBinary();
    if (!tx_done) EYE_CHECK(ESP_ERR_NO_MEM);
    gpio_config_t pins={
        .pin_bit_mask=(1ULL<<PIN_CS1)|(1ULL<<PIN_CS2)|(1ULL<<PIN_BL1)|(1ULL<<PIN_BL2),
        .mode=GPIO_MODE_OUTPUT, .pull_up_en=GPIO_PULLUP_DISABLE,
        .pull_down_en=GPIO_PULLDOWN_DISABLE, .intr_type=GPIO_INTR_DISABLE,
    };
    (void)gpio_set_level(PIN_CS1,1);
    (void)gpio_set_level(PIN_CS2,1);
    EYE_CHECK(gpio_config(&pins));
    EYE_CHECK(gpio_set_level(PIN_CS1,1));
    EYE_CHECK(gpio_set_level(PIN_CS2,1));
    EYE_CHECK(gpio_set_level(PIN_BL1,0));
    EYE_CHECK(gpio_set_level(PIN_BL2,0));
    const spi_bus_config_t bus_cfg=GC9A01_PANEL_BUS_SPI_CONFIG(PIN_SCLK,PIN_MOSI,sizeof(pixels));
    EYE_CHECK(spi_bus_initialize(LCD_HOST,&bus_cfg,SPI_DMA_CH_AUTO));
    eye1=init_eye(PIN_CS1,PIN_RST1);
    eye2=init_eye(PIN_CS2,PIN_RST2);
    clear_both();
    pose_t from={0,0,shapes[0]}, target=from, base=from, displayed=from;
    draw_pose(displayed,displayed);
    EYE_CHECK(gpio_set_level(PIN_BL1,1));
    EYE_CHECK(gpio_set_level(PIN_BL2,1));
    uint32_t now=clock_ms(), moved_at=now;
    uint32_t next_blink=now+BLINK_OPEN_MS, blink_at=0;
    uint32_t next_gaze=now+2000;
    bool blinking=false;
    int last_mode=-1, last_emotion=-1;
    unsigned frames=0;
    uint32_t render_total=0;
    atomic_store(&ready,true);
    ESP_LOGI(TAG,"Both eyes ready (XiaoZhi integration)");
    ESP_LOGI(TAG,"SW_ROT_V3: EYE1=%d deg, EYE2=%d deg", EYE1_ROTATION, EYE2_ROTATION);
    while (1) {
        uint32_t frame_start=clock_ms();
        now=frame_start;
        base=interpolate(from,target,eased(now-moved_at,MOVE_MS));
        bool change=false;
        int mode=atomic_load(&requested_mode);
        int emotion=atomic_load(&requested_emotion);
        if (mode != last_mode || emotion != last_emotion) {
            target.x=0; target.y=0;
            target.s=shapes[emotion];
            switch (mode) {
                case EYES_STARTING: target.s=shapes[3]; break;
                case EYES_CONNECTING: target.s=shapes[0]; target.y=-12; break;
                case EYES_LISTENING: target.s=shapes[2]; break;
                case EYES_THINKING: target.s=shapes[0]; target.y=-15; break;
                case EYES_SPEAKING: break; /* use actual server emotion */
                case EYES_IDLE: break;
                default: break;
            }
            next_gaze=now+rand_between(2000,6000);
            last_mode=mode; last_emotion=emotion;
            change=true;
        }
        if (mode == EYES_IDLE && due(now,next_gaze)) {
            bool center=rand_between(0,99)<30;
            target.x=center?0:rand_between(-20,20);
            target.y=center?0:rand_between(-15,15);
            next_gaze=now+rand_between(2000,6000);
            change=true;
        }
        if (change) { from=base; moved_at=now; }
        if (!blinking && due(now,next_blink)) {
            blinking=true; blink_at=now; ESP_LOGI(TAG,"Blink");
        }
        pose_t out=base;
        if (blinking) {
            uint32_t t=now-blink_at;
            int openness=1000;
            if (t<BLINK_CLOSE_MS) openness=1000-eased(t,BLINK_CLOSE_MS);
            else if (t<BLINK_CLOSE_MS+BLINK_HOLD_MS) openness=0;
            else if (t<BLINK_CLOSE_MS+BLINK_HOLD_MS+BLINK_REOPEN_MS)
                openness=eased(t-BLINK_CLOSE_MS-BLINK_HOLD_MS,BLINK_REOPEN_MS);
            else { blinking=false; next_blink=now+BLINK_OPEN_MS+rand_between(0,BLINK_JITTER_MS); }
            out.s.h=imax(3,lerp(3,base.s.h,openness));
            out.s.curve=lerp(0,base.s.curve,openness);
            out.s.tilt=lerp(0,base.s.tilt,openness);
        }
        if (!equal_pose(displayed,out)) {
            uint32_t render_start=clock_ms();
            draw_pose(displayed,out);
            displayed=out;
            render_total+=clock_ms()-render_start;
            if (++frames==20) {
                ESP_LOGI(TAG,"Mean rendered frame cost: %lu ms",(unsigned long)(render_total/frames));
                frames=0; render_total=0;
            }
        }
        uint32_t used=clock_ms()-frame_start;
        TickType_t wait=used<FRAME_MS?pdMS_TO_TICKS(FRAME_MS-used):1;
        vTaskDelay(wait?wait:1);
    }
}

/* Called only by the board display's SetupUI. Never waits for LCD IO. */
void robot_eyes_start(void)
{
    if (started) return;
    started=true;
    if (xTaskCreate(eyes_task,"robot_eyes",6144,NULL,3,NULL) != pdPASS) {
        started=false;
        ESP_LOGE(TAG,"Could not create eye task; voice remains available");
    }
}
