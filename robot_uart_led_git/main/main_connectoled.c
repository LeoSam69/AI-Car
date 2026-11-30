/* ESP-IDF 5.4.x - ESP32-S3 N16R8 UART bridge + SSD1306 OLED demo.
 * IMPORTANT: GPIO values below are EXAMPLES, not verified for your board.
 * Verify physical pinout and wiring BEFORE powering the hardware.
 * OLED assumes SSD1306 I2C 128x64 at 0x3C; SH1106 requires a different driver.
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"

#define VOICE_UART UART_NUM_1
#define MOTOR_UART UART_NUM_2
#define VOICE_RX_GPIO  18  // EXAMPLE: change after verifying N16R8 pinout
#define MOTOR_TX_GPIO  17  // EXAMPLE: change after verifying N16R8 pinout
#define OLED_SDA_GPIO   8  // EXAMPLE: change after verifying N16R8 pinout
#define OLED_SCL_GPIO   9  // EXAMPLE: change after verifying N16R8 pinout
#define OLED_ADDR     0x3C
#define BAUD          9600
#define OLED_W         128
#define OLED_H          64

static const char *TAG = "robot_main";
static i2c_master_dev_handle_t oled;
static uint8_t framebuffer[OLED_W * OLED_H / 8];
static volatile char current_cmd = 'S';
static int64_t last_cmd_us;

static esp_err_t oled_write(bool command, const uint8_t *data, size_t n) {
    uint8_t buf[17];
    buf[0] = command ? 0x00 : 0x40;
    while (n) {
        size_t k = n > 16 ? 16 : n;
        memcpy(buf + 1, data, k);
        esp_err_t e = i2c_master_transmit(oled, buf, k + 1, 100);
        if (e != ESP_OK) return e;
        data += k; n -= k;
    }
    return ESP_OK;
}
static void oled_cmd(uint8_t c) { oled_write(true, &c, 1); }
static void oled_init(void) {
    i2c_master_bus_handle_t bus;
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = OLED_SDA_GPIO, .scl_io_num = OLED_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_ADDR, .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev, &oled));
    const uint8_t init[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,
      0x8D,0x14,0x20,0x00,0xA1,0xC8,0xDA,0x12,0x81,0x8F,
      0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    for (size_t i=0;i<sizeof(init);i++) oled_cmd(init[i]);
}
static void pixel(int x,int y) {
    if(x>=0 && x<OLED_W && y>=0 && y<OLED_H)
        framebuffer[x+(y/8)*OLED_W] |= (1U << (y&7));
}
static void line(int x0,int y0,int x1,int y1) {
    int dx=x1>x0?x1-x0:x0-x1, sx=x0<x1?1:-1;
    int dy=-(y1>y0?y1-y0:y0-y1), sy=y0<y1?1:-1, err=dx+dy;
    while(1){ pixel(x0,y0); if(x0==x1&&y0==y1) break;
      int e=2*err; if(e>=dy){err+=dy;x0+=sx;} if(e<=dx){err+=dx;y0+=sy;} }
}
static void rect(int x,int y,int w,int h,bool fill) {
    for(int j=0;j<h;j++) for(int i=0;i<w;i++)
      if(fill||i==0||i==w-1||j==0||j==h-1) pixel(x+i,y+j);
}
static void eye(int x,int y,bool blink) {
    if(blink) { line(x,y+15,x+35,y+15); return; }
    rect(x,y,36,30,false); rect(x+12,y+8,12,16,true);
}
static void arrow(char c) {
    if(c=='L'){ line(12,32,114,32);line(12,32,40,12);line(12,32,40,52); }
    if(c=='R'){ line(12,32,114,32);line(114,32,86,12);line(114,32,86,52); }
    if(c=='F'){ line(64,6,64,57);line(64,6,42,30);line(64,6,86,30); }
    if(c=='B'){ line(64,6,64,57);line(64,57,42,33);line(64,57,86,33); }
}
static void oled_show(void) {
    oled_cmd(0x21);oled_cmd(0);oled_cmd(127);
    oled_cmd(0x22);oled_cmd(0);oled_cmd(7);
    esp_err_t e=oled_write(false,framebuffer,sizeof(framebuffer));
    if(e!=ESP_OK) ESP_LOGW(TAG,"OLED transfer error: %s",esp_err_to_name(e));
}
static void oled_task(void *arg) {
    oled_init();
    while(1) {
        memset(framebuffer,0,sizeof(framebuffer));
        int64_t now=esp_timer_get_time();
        char c=current_cmd;
        bool recent=(now-last_cmd_us)<1500000;
        if(recent && (c=='L'||c=='R'||c=='F'||c=='B')) arrow(c);
        else if(c=='A') { rect(7,9,114,46,false); eye(15,16,false); eye(77,16,false); }
        else if(recent && c=='S') { line(20,12,108,52);line(108,12,20,52); }
        else { bool blink=((now/100000)%43)<2; eye(16,17,blink);eye(76,17,blink); }
        oled_show();
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}
static bool valid_cmd(char c) { return strchr("FBLRSAM",c)!=NULL && c!='\0'; }
static void uart_init_one(uart_port_t port,int tx,int rx) {
    uart_config_t cfg={.baud_rate=BAUD,.data_bits=UART_DATA_8_BITS,
      .parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,
      .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(port,1024,0,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(port,&cfg));
    ESP_ERROR_CHECK(uart_set_pin(port,tx,rx,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
}
void app_main(void) {
    uart_init_one(VOICE_UART,UART_PIN_NO_CHANGE,VOICE_RX_GPIO);
    uart_init_one(MOTOR_UART,MOTOR_TX_GPIO,UART_PIN_NO_CHANGE);
    last_cmd_us=esp_timer_get_time();
    xTaskCreate(oled_task,"oled",4096,NULL,4,NULL);
    ESP_LOGI(TAG,"UART bridge started (GPIOs are example assignments)");
    uint8_t b;
    while(1) {
        int n=uart_read_bytes(VOICE_UART,&b,1,pdMS_TO_TICKS(50));
        if(n==1 && valid_cmd((char)b)) {
            current_cmd=(char)b; last_cmd_us=esp_timer_get_time();
            uart_write_bytes(MOTOR_UART,(const char *)&b,1);
            ESP_LOGI(TAG,"Voice -> motor: %c",b);
        }
    }
}
