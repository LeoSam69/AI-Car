/* ESP-IDF 5.4.x, ESP32-S3 N16R8, SSD1306 128x64 OLED at 0x3C.
 * Voice AI TX GPIO43 -> main RX GPIO18 (UART1, 9600 8N1)
 * Main TX GPIO17 (UART2) -> motor controller RX (3.3V logic)
 * OLED SDA GPIO8, SCL GPIO9, VCC 3V3, GND common.
 * Disconnect USB power before wiring. Confirm board pinout.
 */
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"

    #define VOICE_UART UART_NUM_1
#define MOTOR_UART UART_NUM_2
#define VOICE_RX_GPIO 18
#define MOTOR_TX_GPIO 17
#define OLED_SDA_GPIO 8
#define OLED_SCL_GPIO 9
#define OLED_ADDR 0x3C
#define BAUD 9600
#define OLED_W 128
#define OLED_H 64

static const char *TAG = "robot_main";
static i2c_master_dev_handle_t oled;
static uint8_t framebuffer[OLED_W * OLED_H / 8];
static volatile char current_cmd = 'S';
static volatile int64_t last_cmd_us = 0;

static esp_err_t oled_write(bool command, const uint8_t *data, size_t n) {
    uint8_t buf[17];
    buf[0] = command ? 0x00 : 0x40;
    while (n) {
        size_t k = n > 16 ? 16 : n;
        memcpy(buf + 1, data, k);
        esp_err_t e = i2c_master_transmit(oled, buf, k + 1, 100);
        if (e != ESP_OK) return e;
        data += k;
        n -= k;
    }
    return ESP_OK;
}
static esp_err_t oled_cmd(uint8_t c) { return oled_write(true, &c, 1); }
static esp_err_t oled_init(void) {
    i2c_master_bus_handle_t bus;
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = OLED_SDA_GPIO,
        .scl_io_num = OLED_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t e = i2c_new_master_bus(&cfg, &bus);
    if (e != ESP_OK) return e;
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_ADDR,
        .scl_speed_hz = 400000,
    };
    e = i2c_master_bus_add_device(bus, &dev, &oled);
    if (e != ESP_OK) return e;
    const uint8_t init[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,
        0x8D,0x14,0x20,0x00,0xA1,0xC8,0xDA,0x12,0x81,0x8F,
        0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    for (size_t i = 0; i < sizeof(init); ++i) {
        e = oled_cmd(init[i]);
        if (e != ESP_OK) return e;
    }
    return ESP_OK;
}
static void pixel(int x, int y) {
    if (x >= 0 && x < OLED_W && y >= 0 && y < OLED_H)
        framebuffer[x + (y / 8) * OLED_W] |= (uint8_t)(1U << (y & 7));
}
static void rounded_rect(int x, int y, int w, int h, int r) {
    for (int yy = 0; yy < h; ++yy) {
        for (int xx = 0; xx < w; ++xx) {
            int cx = xx < r ? r : (xx >= w-r ? w-r-1 : xx);
            int cy = yy < r ? r : (yy >= h-r ? h-r-1 : yy);
            int dx = xx-cx, dy = yy-cy;
            if (dx*dx + dy*dy <= r*r) pixel(x+xx,y+yy);
        }
    }
}
static void eyes(int shift, int openness) {
    if (openness <= 4) {
        rounded_rect(24 + shift, 30, 30, 4, 2);
        rounded_rect(74 + shift, 30, 30, 4, 2);
    } else {
        int h = openness;
        int y = 32 - h/2;
        rounded_rect(24 + shift, y, 30, h, h > 16 ? 10 : 3);
        rounded_rect(74 + shift, y, 30, h, h > 16 ? 10 : 3);
    }
}
static void happy_eyes(void) {
    for (int i = 0; i <= 30; ++i) {
        int y = 40 - (15 * (15-abs(i-15)))/15;
        for (int t=0;t<4;t++) { pixel(24+i,y+t); pixel(74+i,y+t); }
    }
}
/* Filled triangle using edge-function rasterization. */
static void fill_triangle(int x0, int y0, int x1, int y1, int x2, int y2) {
    int minx = x0, maxx = x0, miny = y0, maxy = y0;
    if (x1 < minx) minx = x1;
    if (x2 < minx) minx = x2;
    if (x1 > maxx) maxx = x1;
    if (x2 > maxx) maxx = x2;
    if (y1 < miny) miny = y1;
    if (y2 < miny) miny = y2;
    if (y1 > maxy) maxy = y1;
    if (y2 > maxy) maxy = y2;
    int area = (x1-x0)*(y2-y0) - (y1-y0)*(x2-x0);
    if (area == 0) return;
    for (int y = miny; y <= maxy; ++y) {
        for (int x = minx; x <= maxx; ++x) {
            int a = (x1-x0)*(y-y0) - (y1-y0)*(x-x0);
            int b = (x2-x1)*(y-y1) - (y2-y1)*(x-x1);
            int c = (x0-x2)*(y-y2) - (y0-y2)*(x-x2);
            if ((a >= 0 && b >= 0 && c >= 0) ||
                (a <= 0 && b <= 0 && c <= 0)) pixel(x, y);
        }
    }
}
static void arrow(char c) {
    switch (c) {
        case 'F':
            fill_triangle(64, 5, 32, 32, 96, 32);
            rounded_rect(53, 28, 22, 30, 3);
            break;
        case 'B':
            rounded_rect(53, 6, 22, 30, 3);
            fill_triangle(32, 32, 96, 32, 64, 59);
            break;
        case 'L':
            fill_triangle(10, 32, 43, 8, 43, 56);
            rounded_rect(39, 23, 76, 18, 3);
            break;
        case 'R':
            rounded_rect(13, 23, 76, 18, 3);
            fill_triangle(85, 8, 118, 32, 85, 56);
            break;
    }
}
static esp_err_t oled_show(void) {
    esp_err_t e;
    const uint8_t cmds[] = {0x21,0,127,0x22,0,7};
    for (size_t i=0;i<sizeof(cmds);++i) {
        e=oled_cmd(cmds[i]);
        if(e!=ESP_OK) return e;
    }
    return oled_write(false,framebuffer,sizeof(framebuffer));
}
static void oled_task(void *arg) {
    esp_err_t e = oled_init();
    if (e != ESP_OK) {
        ESP_LOGE(TAG,"OLED init failed: %s",esp_err_to_name(e));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG,"OLED initialized at 0x%02X",OLED_ADDR);
    int64_t start = esp_timer_get_time();
    int64_t next_blink = start + 3500000;
    int64_t blink_end = 0;
    unsigned int blink_count = 0;
    while (1) {
        int64_t now = esp_timer_get_time();
        memset(framebuffer,0,sizeof(framebuffer));
        char c = current_cmd;
        bool recent = (now - last_cmd_us) < 1500000;
        if (recent && (c=='L'||c=='R'||c=='F'||c=='B')) {
            arrow(c);
        } else if (c=='A') {
            happy_eyes();
        } else if (recent && c=='S') {
            eyes(0,4);
        } else {
            if (now >= next_blink) {
                blink_end = now + 180000;
                next_blink = now + 3500000 + (blink_count++ % 4) * 450000;
            }
            int openness = 38;
            int64_t elapsed = now - start;
            if (elapsed < 600000) openness = 4;
            else if (elapsed < 1000000) openness = 4 + (int)((elapsed - 600000)*34/400000);
            else if (now < blink_end) openness = 4;
            eyes(0, openness);
        }
        e=oled_show();
        if(e!=ESP_OK) ESP_LOGW(TAG,"OLED transfer error: %s",esp_err_to_name(e));
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
static bool valid_cmd(char c) {
    return c != '\0' && strchr("FBLRSAM",c) != NULL;
}
static void uart_init_one(uart_port_t port, int tx, int rx) {
    uart_config_t cfg = {
        .baud_rate = BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(port,1024,0,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(port,&cfg));
    ESP_ERROR_CHECK(uart_set_pin(port,tx,rx,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
}
void app_main(void) {
    uart_init_one(VOICE_UART,UART_PIN_NO_CHANGE,VOICE_RX_GPIO);
    uart_init_one(MOTOR_UART,MOTOR_TX_GPIO,UART_PIN_NO_CHANGE);
    last_cmd_us=esp_timer_get_time();
    xTaskCreate(oled_task,"oled",4096,NULL,4,NULL);
    ESP_LOGI(TAG,"UART bridge started: voice RX GPIO%d -> motor TX GPIO%d",VOICE_RX_GPIO,MOTOR_TX_GPIO);
    uint8_t b;
    while(1) {
        int n=uart_read_bytes(VOICE_UART,&b,1,pdMS_TO_TICKS(50));
        if(n==1 && valid_cmd((char)b)) {
            current_cmd=(char)b;
            last_cmd_us=esp_timer_get_time();
            uart_write_bytes(MOTOR_UART,(const char *)&b,1);
            ESP_LOGI(TAG,"Voice -> motor: %c",b);
        }
    }
}
