#pragma once
#include "esp_err.h"

// Starts a private 2.4 GHz Wi-Fi access point and a camera HTTP server.
// Does not modify the voice-recognition task, I2S, or UART.
esp_err_t robot_camera_start(void);
