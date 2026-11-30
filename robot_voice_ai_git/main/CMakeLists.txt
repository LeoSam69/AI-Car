
idf_component_register(
    SRCS
        "main.c"
        "robot_camera.c"

    INCLUDE_DIRS "."

    PRIV_REQUIRES
        espressif__esp-sr
        espressif__esp32-camera
        esp_driver_i2s
        esp_driver_uart
        esp_timer
        esp_wifi
        esp_event
        esp_netif
        esp_http_server
        nvs_flash

    EMBED_FILES
        "forward_16k.wav"
        "backward_16k.wav"
        "left_16k.wav"
        "right_16k.wav"
        "stop_16k.wav"
        "auto_on_16k.wav"
        "auto_off_16k.wav"
)
