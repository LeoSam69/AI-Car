#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "esp_random.h"
#include "robot_camera.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "freertos/semphr.h"

static const char *TAG = "ROBOT_CAMERA";
#define CAMERA_SSID "RobotCar-Camera"
#define CAMERA_PASS "RobotCam2026"  // Change before using in public
#define CAMERA_PORT 80
#define WEB_PASSWORD "metrobot"
static char web_session[17];

// DFRobot DFR1154 ESP32-S3 AI Camera V1.1 OV3660 pin mapping.
// Verify against the exact revision's schematic if camera init fails.
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 5
#define CAM_PIN_SIOD 8
#define CAM_PIN_SIOC 9
#define CAM_PIN_D0 16
#define CAM_PIN_D1 18
#define CAM_PIN_D2 21
#define CAM_PIN_D3 17
#define CAM_PIN_D4 14
#define CAM_PIN_D5 7
#define CAM_PIN_D6 6
#define CAM_PIN_D7 4
#define CAM_PIN_VSYNC 1
#define CAM_PIN_HREF 2
#define CAM_PIN_PCLK 15

// The web control sends exactly the same UART letters as voice recognition.
extern void robot_web_uart_send(char command);
static SemaphoreHandle_t web_lock;
static esp_timer_handle_t web_watchdog;
static bool web_moving = false;
static char last_web_cmd = 0;
static int64_t web_last_ms = 0;
#define WEB_TIMEOUT_MS 700

static void web_watchdog_cb(void *arg)
{
    (void)arg;
    bool stop = false;
    if (xSemaphoreTake(web_lock, 0) == pdTRUE) {
        if (web_moving && esp_timer_get_time()/1000 - web_last_ms > WEB_TIMEOUT_MS) {
            web_moving = false;
            last_web_cmd = 'S';
            stop = true;
        }
        xSemaphoreGive(web_lock);
    }
    if (stop) {
        robot_web_uart_send('S');
        ESP_LOGW(TAG, "Web control timeout: STOP");
    }
}

static bool web_authorized(httpd_req_t *req)
{
    char cookie[128] = {0};
    if (httpd_req_get_hdr_value_str(req, "Cookie", cookie, sizeof(cookie)) != ESP_OK)
        return false;
    char *p = strstr(cookie, "robot_session=");
    if (!p || (p != cookie && p[-1] != ' ' && p[-1] != ';')) return false;
    p += strlen("robot_session=");
    return strncmp(p, web_session, 16) == 0 &&
           (p[16] == '\0' || p[16] == ';' || p[16] == ' ');
}

static esp_err_t login_handler(httpd_req_t *req)
{
    char body[64] = {0};
    int total = req->content_len;
    if (total <= 0 || total >= (int)sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid password request");
    int offset = 0;
    while (offset < total) {
        int n = httpd_req_recv(req, body + offset, total - offset);
        if (n <= 0) return ESP_FAIL;
        offset += n;
    }
    if (strcmp(body, WEB_PASSWORD) != 0)
        return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "Incorrect password");
    char cookie[96];
    snprintf(cookie, sizeof(cookie), "robot_session=%s; Path=/; HttpOnly; SameSite=Strict", web_session);
    httpd_resp_set_hdr(req, "Set-Cookie", cookie);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t auth_status_handler(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (!web_authorized(req))
        return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "Locked");
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t command_handler(httpd_req_t *req)
{
    if (!web_authorized(req))
        return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "Password required");
    char query[32] = {0}, cmd[4] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "c", cmd, sizeof(cmd)) != ESP_OK ||
        strlen(cmd) != 1 || !strchr("FBLRSAM", cmd[0])) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid command");
    }
    char c = cmd[0];
    if (xSemaphoreTake(web_lock, pdMS_TO_TICKS(100)) != pdTRUE)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Busy");
    // Repeated requests act as a heartbeat, but avoid flooding the Arduino UART.
    bool send = c != last_web_cmd || c == 'S';
    if (c == 'S') {
        web_moving = false;
    } else if (strchr("FBLR", c)) {
        web_moving = true;
        web_last_ms = esp_timer_get_time()/1000;
    } else {
        web_moving = false;
    }
    last_web_cmd = c;
    xSemaphoreGive(web_lock);
    if (send) robot_web_uart_send(c);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t index_handler(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><html><head><meta charset=\"UTF-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1,user-scalable=no\"><title>Robot Car Control</title>"
        "<style>body{font-family:system-ui,sans-serif;background:#101827;color:white;text-align:center;margin:12px}img{width:100%;max-width:640px;border-radius:12px;background:#202b3c;min-height:140px}button{touch-action:none;user-select:none;-webkit-user-select:none;border:0;border-radius:12px;padding:18px 24px;font-size:19px;font-weight:bold;background:#334963;color:white;margin:4px}.stop{background:#b72f3c}.mode{background:#27685b}.active{background:#1877dc}#status{color:#b8c7d8}small{color:#9eb1c8}input{padding:14px;border-radius:8px;font-size:19px}#controls{display:none}#error{color:#ffb0b0}</style></head><body>"
        "<h2>Robot Car Control</h2><div id=\"gate\"><p>Enter password to control the robot</p><input id=\"pw\" type=\"password\" placeholder=\"Password\" autocomplete=\"off\"><button id=\"unlock\">Unlock</button><p id=\"error\"></p></div>"
        "<div id=\"controls\"><img id=\"cam\" alt=\"Live camera\"><p id=\"status\">Ready - hold a direction to move</p><div><button data-c=\"F\">▲ Forward</button></div><div><button data-c=\"L\">◀ Left</button><button class=\"stop\" id=\"stop\">■ STOP</button><button data-c=\"R\">Right ▶</button></div><div><button data-c=\"B\">▼ Backward</button></div><div><button class=\"mode\" id=\"auto\">Auto ON</button><button class=\"mode\" id=\"manual\">Auto OFF</button></div><small>Hold to move. Release to stop. Voice commands still work.</small></div>"
        "<script>"
        "const status=document.getElementById('status');let held=null,timer=null,authorized=false;"
        "function unlockUI(){authorized=true;document.getElementById('gate').style.display='none';document.getElementById('controls').style.display='block';document.getElementById('cam').src='http://'+location.hostname+':81/stream';}"
        "async function login(){const pw=document.getElementById('pw');const r=await fetch('/login',{method:'POST',body:pw.value,cache:'no-store'}).catch(()=>null);pw.value='';if(r&&r.ok)unlockUI();else document.getElementById('error').textContent='Incorrect password or connection error';}"
        "document.getElementById('unlock').onclick=login;document.getElementById('pw').addEventListener('keydown',e=>{if(e.key==='Enter')login()});"
        "fetch('/auth',{cache:'no-store'}).then(r=>{if(r.ok)unlockUI()}).catch(()=>{});"
        "async function send(c){if(!authorized)return;try{const r=await fetch('/cmd?c='+encodeURIComponent(c),{cache:'no-store'});if(r.status===401){authorized=false;release(false);document.getElementById('controls').style.display='none';document.getElementById('gate').style.display='block';document.getElementById('cam').removeAttribute('src');}else if(!r.ok)status.textContent='Command error';}catch(e){status.textContent='Connection lost';}}"
        "function release(sendStop=true){if(!held)return;held.classList.remove('active');held=null;clearInterval(timer);timer=null;if(sendStop)send('S');status.textContent='STOP';}"
        "document.querySelectorAll('[data-c]').forEach(b=>{b.addEventListener('pointerdown',e=>{if(!authorized)return;e.preventDefault();if(held)release();held=b;b.classList.add('active');try{b.setPointerCapture(e.pointerId)}catch(e){}send(b.dataset.c);status.textContent='Moving '+b.textContent;timer=setInterval(()=>{if(held)send(held.dataset.c)},180)});['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,()=>release()))});"
        "document.getElementById('stop').onclick=()=>{release();send('S')};document.getElementById('auto').onclick=()=>{release();send('A');status.textContent='AUTO ON'};document.getElementById('manual').onclick=()=>{release();send('M');status.textContent='AUTO OFF'};"
        "window.addEventListener('blur',()=>release());document.addEventListener('visibilitychange',()=>{if(document.hidden)release()});"
        "</script></body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t snapshot_handler(httpd_req_t *req)
{
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera capture failed");
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return err;
}

static esp_err_t stream_handler(httpd_req_t *req)
{
    esp_err_t err = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
    if (err != ESP_OK) return err;
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { err = ESP_FAIL; break; }
        char header[128];
        int len = snprintf(header, sizeof(header),
            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
        if (len < 0 || len >= (int)sizeof(header)) {
            esp_camera_fb_return(fb);
            err = ESP_FAIL;
            break;
        }
        err = httpd_resp_send_chunk(req, header, len);
        if (err == ESP_OK) err = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        if (err == ESP_OK) err = httpd_resp_send_chunk(req, "\r\n", 2);
        esp_camera_fb_return(fb);
        if (err != ESP_OK) break;  // Client disconnected
        vTaskDelay(pdMS_TO_TICKS(200));  // Cap at roughly 5 fps; voice AI gets CPU time
    }
    return err;
}

static esp_err_t start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = CAMERA_PORT;
    config.stack_size = 8192;
    config.max_open_sockets = 5;
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) return err;
    httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = index_handler};
    httpd_uri_t snap = {.uri = "/jpg", .method = HTTP_GET, .handler = snapshot_handler};
    httpd_uri_t cmd = {.uri = "/cmd", .method = HTTP_GET, .handler = command_handler};
    httpd_uri_t login = {.uri = "/login", .method = HTTP_POST, .handler = login_handler};
    httpd_uri_t auth = {.uri = "/auth", .method = HTTP_GET, .handler = auth_status_handler};
    if ((err = httpd_register_uri_handler(server, &root)) != ESP_OK ||
        (err = httpd_register_uri_handler(server, &snap)) != ESP_OK ||
        (err = httpd_register_uri_handler(server, &cmd)) != ESP_OK ||
        (err = httpd_register_uri_handler(server, &login)) != ESP_OK ||
        (err = httpd_register_uri_handler(server, &auth)) != ESP_OK) {
        httpd_stop(server);
        return err;
    }
    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = 81;
    stream_config.ctrl_port = config.ctrl_port + 1;
    stream_config.stack_size = 8192;
    stream_config.max_open_sockets = 2;
    httpd_handle_t stream_server = NULL;
    err = httpd_start(&stream_server, &stream_config);
    if (err != ESP_OK) { httpd_stop(server); return err; }
    httpd_uri_t stream = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler};
    err = httpd_register_uri_handler(stream_server, &stream);
    if (err != ESP_OK) { httpd_stop(stream_server); httpd_stop(server); }
    return err;
}

esp_err_t robot_camera_start(void)
{
    snprintf(web_session, sizeof(web_session), "%08lx%08lx",
             (unsigned long)esp_random(), (unsigned long)esp_random());
    // ESP-SR needs PSRAM; one JPEG frame buffer minimizes contention.
    camera_config_t cam = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,
        .xclk_freq_hz = 10000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_QVGA,
        .jpeg_quality = 20,
        .fb_count = 1,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };
    esp_err_t err = esp_camera_init(&cam);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return err;
    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t wifi_init = WIFI_INIT_CONFIG_DEFAULT();
    if ((err = esp_wifi_init(&wifi_init)) != ESP_OK) return err;
    wifi_config_t ap = {0};
    strcpy((char *)ap.ap.ssid, CAMERA_SSID);
    strcpy((char *)ap.ap.password, CAMERA_PASS);
    ap.ap.ssid_len = strlen(CAMERA_SSID);
    ap.ap.channel = 1;
    ap.ap.max_connection = 2;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.pmf_cfg.required = false;
    if ((err = esp_wifi_set_mode(WIFI_MODE_AP)) != ESP_OK) return err;
    if ((err = esp_wifi_set_config(WIFI_IF_AP, &ap)) != ESP_OK) return err;
    if ((err = esp_wifi_start()) != ESP_OK) return err;
    web_lock = xSemaphoreCreateMutex();
    if (!web_lock) return ESP_ERR_NO_MEM;
    const esp_timer_create_args_t timer_args = {
        .callback = web_watchdog_cb, .name = "web_deadman"
    };
    if ((err = esp_timer_create(&timer_args, &web_watchdog)) != ESP_OK) return err;
    if ((err = esp_timer_start_periodic(web_watchdog, 200000)) != ESP_OK) return err;
    if ((err = start_http_server()) != ESP_OK) return err;
    ESP_LOGI(TAG, "Wi-Fi: %s  Password: %s", CAMERA_SSID, CAMERA_PASS);
    ESP_LOGI(TAG, "Camera page: http://192.168.4.1/  Snapshot: /jpg  Stream: :81/stream");
    return ESP_OK;
}
