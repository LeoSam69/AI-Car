
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <limits.h>
#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"

#include "model_path.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "robot_camera.h"

#define ROBOT_UART UART_NUM_1
#define ROBOT_TX_GPIO 43
#define ROBOT_BAUD_RATE 9600

#define MIC_CLK_GPIO 38
#define MIC_DATA_GPIO 39

#define AUDIO_SAMPLE_RATE 16000

// Experimental voice activity threshold
#define VOICE_RMS_THRESHOLD 100.0f

// Remember recent voice activity for 2 seconds
#define VOICE_HISTORY_MS 2000

// Print audio diagnostics every 100 chunks
#define DIAGNOSTIC_CHUNKS 100

static const char *TAG = "VOICE_AI";

// Speaker: tested I2S pins on DFRobot ESP32-S3 AI Camera V1.1.
#define SPK_BCLK_GPIO 45
#define SPK_WS_GPIO   46
#define SPK_DOUT_GPIO 42

#define WAV_SYMBOL(name) \
    extern const uint8_t name##_start[] asm("_binary_" #name "_16k_wav_start"); \
    extern const uint8_t name##_end[] asm("_binary_" #name "_16k_wav_end");

WAV_SYMBOL(forward)
WAV_SYMBOL(backward)
WAV_SYMBOL(left)
WAV_SYMBOL(right)
WAV_SYMBOL(stop)
WAV_SYMBOL(auto_on)
WAV_SYMBOL(auto_off)

static i2s_chan_handle_t speaker_tx = NULL;

static void speaker_init(void)
{
    // PDM microphone already owns I2S_NUM_0; use a separate controller.
    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &speaker_tx, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = SPK_BCLK_GPIO,
            .ws = SPK_WS_GPIO,
            .dout = SPK_DOUT_GPIO,
            .din = I2S_GPIO_UNUSED,
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(speaker_tx, &std_cfg));
    // Keep TX disabled between replies to prevent idle output noise.
    ESP_LOGI(TAG, "Speaker initialized on I2S1 (TX idle)");
}

static uint32_t wav_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t wav_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void speaker_play_wav(const char *phrase,
                             const uint8_t *start,
                             const uint8_t *end)
{
    const size_t file_size = (size_t)(end - start);
    if (file_size < 44 || memcmp(start, "RIFF", 4) != 0 ||
        memcmp(start + 8, "WAVE", 4) != 0) {
        ESP_LOGE(TAG, "Invalid WAV: %s", phrase);
        return;
    }

    // Locate RIFF chunks instead of assuming a fixed 44-byte header.
    const uint8_t *pcm = NULL;
    size_t pcm_size = 0;
    bool format_ok = false;
    for (size_t offset = 12; offset + 8 <= file_size;) {
        const uint8_t *chunk = start + offset;
        const uint32_t chunk_len = wav_le32(chunk + 4);
        const size_t remaining = file_size - offset - 8;
        if ((size_t)chunk_len > remaining) {
            ESP_LOGE(TAG, "Corrupt WAV chunk: %s", phrase);
            return;
        }
        if (memcmp(chunk, "fmt ", 4) == 0 && chunk_len >= 16) {
            const uint8_t *fmt = chunk + 8;
            format_ok = wav_le16(fmt) == 1 &&
                        wav_le16(fmt + 2) == 1 &&
                        wav_le32(fmt + 4) == AUDIO_SAMPLE_RATE &&
                        wav_le16(fmt + 14) == 16;
        } else if (memcmp(chunk, "data", 4) == 0) {
            pcm = chunk + 8;
            pcm_size = chunk_len;
        }
        const size_t advance = 8 + (size_t)chunk_len + (chunk_len & 1u);
        if (advance > file_size - offset) break;
        offset += advance;
    }
    if (!format_ok || pcm == NULL || pcm_size < 2) {
        ESP_LOGE(TAG, "WAV must be PCM 16kHz 16-bit mono: %s", phrase);
        return;
    }

    ESP_ERROR_CHECK(i2s_channel_enable(speaker_tx));
    ESP_LOGI(TAG, "SPEAKING: %s", phrase);
    int16_t stereo[256 * 2];
    for (size_t pos = 0; pos + 1 < pcm_size;) {
        size_t frames = (pcm_size - pos) / 2;
        if (frames > 256) frames = 256;
        for (size_t i = 0; i < frames; i++) {
            const size_t off = pos + i * 2;
            const uint16_t raw = (uint16_t)pcm[off] |
                                 ((uint16_t)pcm[off + 1] << 8);
            stereo[2 * i] = (int16_t)raw;
            stereo[2 * i + 1] = (int16_t)raw;
        }
        const size_t requested = frames * 2 * sizeof(int16_t);
        size_t written = 0;
        ESP_ERROR_CHECK(i2s_channel_write(speaker_tx, stereo,
                                          requested, &written, portMAX_DELAY));
        if (written != requested) {
            ESP_LOGE(TAG, "Incomplete speaker I2S write (%u/%u)",
                     (unsigned)written, (unsigned)requested);
            break;
        }
        pos += frames * 2;
    }

    // Write silence to flush the last queued speech samples, then stop TX.
    // 256 stereo frames = 16ms at 16kHz; 6 blocks = 96ms of silence.
    memset(stereo, 0, sizeof(stereo));
    for (int i = 0; i < 6; ++i) {
        size_t written = 0;
        ESP_ERROR_CHECK(i2s_channel_write(speaker_tx, stereo,
                         sizeof(stereo), &written, portMAX_DELAY));
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(i2s_channel_disable(speaker_tx));
    ESP_LOGI(TAG, "Speaker TX stopped");
}

static void speaker_reply(int command_id, i2s_chan_handle_t mic_rx)
{
    const uint8_t *start = NULL, *end = NULL;
    const char *phrase = NULL;
    switch (command_id) {
        case 1: start = forward_start;  end = forward_end;  phrase = "Moving forward"; break;
        case 2: start = backward_start; end = backward_end; phrase = "Moving backward"; break;
        case 7:
        case 3: start = left_start;     end = left_end;     phrase = "Turning left"; break;
        case 6:
        case 4: start = right_start;    end = right_end;    phrase = "Turning right"; break;
        case 5: start = stop_start;     end = stop_end;     phrase = "Stopping"; break;
        case 8: start = auto_on_start; end = auto_on_end; phrase = "Auto mode on"; break;
        case 9: start = auto_off_start; end = auto_off_end; phrase = "Manual mode on"; break;
        default: return;
    }

    // Do not capture the robot's own speech.
    ESP_ERROR_CHECK(i2s_channel_disable(mic_rx));
    speaker_play_wav(phrase, start, end);
    ESP_ERROR_CHECK(i2s_channel_enable(mic_rx));
    ESP_LOGI(TAG, "Microphone resumed");
}


static void robot_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = ROBOT_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(ROBOT_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(ROBOT_UART, ROBOT_TX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(ROBOT_UART, 256, 0, 0, NULL, 0));
    ESP_LOGI(TAG, "Robot UART1 ready: TX GPIO%d, %d baud",
             ROBOT_TX_GPIO, ROBOT_BAUD_RATE);
}

static void robot_send(char command)
{
    int written = uart_write_bytes(ROBOT_UART, &command, 1);
    if (written != 1) {
        ESP_LOGE(TAG, "UART failed to send %c", command);
    } else {
        ESP_LOGI(TAG, "UART SENT: %c", command);
    }
}

// Web and voice share the same UART command protocol.
void robot_web_uart_send(char command)
{
    robot_send(command);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting Offline Voice Recognition");
    robot_uart_init();
    speaker_init();

    // =====================================
    // 1. Load English MultiNet model
    // =====================================

    srmodel_list_t *models = esp_srmodel_init("model");

    if (models == NULL) {
        ESP_LOGE(TAG, "Cannot load models");
        return;
    }

    char *model_name = esp_srmodel_filter(
        models,
        ESP_MN_PREFIX,
        ESP_MN_ENGLISH
    );

    if (model_name == NULL) {
        ESP_LOGE(TAG, "English MultiNet not found");
        esp_srmodel_deinit(models);
        return;
    }

    esp_mn_iface_t *multinet =
        esp_mn_handle_from_name(model_name);

    if (multinet == NULL) {
        ESP_LOGE(TAG, "Cannot get MultiNet interface");
        esp_srmodel_deinit(models);
        return;
    }

    model_iface_data_t *model_data =
        multinet->create(model_name, 6000);

    if (model_data == NULL) {
        ESP_LOGE(TAG, "MultiNet creation failed");
        esp_srmodel_deinit(models);
        return;
    }

    ESP_LOGI(TAG, "MultiNet created");

    // Camera failure must not prevent the working voice robot from running.
    esp_err_t camera_err = robot_camera_start();
    if (camera_err != ESP_OK) {
        ESP_LOGW(TAG, "Camera unavailable (%s); continuing voice-only",
                 esp_err_to_name(camera_err));
    }

    // =====================================
    // 2. Register voice commands
    // =====================================

    ESP_ERROR_CHECK(
        esp_mn_commands_alloc(multinet, model_data)
    );

    ESP_ERROR_CHECK(esp_mn_commands_clear());

    ESP_ERROR_CHECK(
        esp_mn_commands_add(1, "forward")
    );

    ESP_ERROR_CHECK(
        esp_mn_commands_add(2, "backward")
    );

    ESP_ERROR_CHECK(
        esp_mn_commands_add(3, "turn left")
    );

    ESP_ERROR_CHECK(
        esp_mn_commands_add(4, "turn right")
    );

    ESP_ERROR_CHECK(
        esp_mn_commands_add(5, "stop")
    );

// Alternative voice commands
    ESP_ERROR_CHECK(
        esp_mn_commands_add(6, "go right"));

    ESP_ERROR_CHECK(
        esp_mn_commands_add(7, "go left"));

    ESP_ERROR_CHECK(esp_mn_commands_add(8, "auto on"));
    ESP_ERROR_CHECK(esp_mn_commands_add(9, "auto off"));


    esp_mn_error_t *errors =
        esp_mn_commands_update();

    if (errors != NULL) {
        ESP_LOGE(TAG, "Command update failed");
        return;
    }

    ESP_LOGI(TAG, "Voice commands updated");

    multinet->print_active_speech_commands(model_data);

    int sample_rate =
        multinet->get_samp_rate(model_data);

    int chunk_size =
        multinet->get_samp_chunksize(model_data);

    ESP_LOGI(TAG, "Sample rate: %d", sample_rate);
    ESP_LOGI(TAG, "Chunk size: %d", chunk_size);

    if (sample_rate != AUDIO_SAMPLE_RATE) {
        ESP_LOGE(TAG, "Unexpected sample rate");
        return;
    }

    // =====================================
    // 3. Initialize PDM microphone
    // =====================================

    i2s_chan_handle_t rx_handle = NULL;

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_0,
            I2S_ROLE_MASTER
        );

    ESP_ERROR_CHECK(
        i2s_new_channel(
            &chan_cfg,
            NULL,
            &rx_handle
        )
    );

    i2s_pdm_rx_config_t pdm_cfg = {0};

    pdm_cfg.clk_cfg =
        (i2s_pdm_rx_clk_config_t)
        I2S_PDM_RX_CLK_DEFAULT_CONFIG(
            AUDIO_SAMPLE_RATE
        );

    pdm_cfg.slot_cfg =
        (i2s_pdm_rx_slot_config_t)
        I2S_PDM_RX_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT,
            I2S_SLOT_MODE_MONO
        );

    pdm_cfg.gpio_cfg.clk = MIC_CLK_GPIO;
    pdm_cfg.gpio_cfg.din = MIC_DATA_GPIO;
    pdm_cfg.gpio_cfg.invert_flags.clk_inv = false;

    ESP_ERROR_CHECK(
        i2s_channel_init_pdm_rx_mode(
            rx_handle,
            &pdm_cfg
        )
    );

    ESP_ERROR_CHECK(
        i2s_channel_enable(rx_handle)
    );

    ESP_LOGI(TAG, "PDM Microphone initialized");

    // =====================================
    // 4. Allocate audio buffer
    // =====================================

    int16_t *audio_buffer = heap_caps_malloc(
        chunk_size * sizeof(int16_t),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
    );

    if (audio_buffer == NULL) {
        ESP_LOGE(TAG, "Audio buffer allocation failed");
        return;
    }

    // =====================================
    // 5. Diagnostic and gate variables
    // =====================================

    int diagnostic_count = 0;
    int max_peak = 0;
    double max_rms = 0.0;

    int32_t dc_estimate = 0;
    bool dc_initialized = false;

    // -1 means no voice activity detected yet
    int64_t last_voice_time_ms = -1;

    ESP_LOGI(TAG, "Voice RMS threshold: %.1f",
             VOICE_RMS_THRESHOLD);

    ESP_LOGI(TAG, "Voice history: %d ms",
             VOICE_HISTORY_MS);

    ESP_LOGI(TAG, "READY: Speak English commands");

    // =====================================
    // 6. Main audio processing loop
    // =====================================

    while (1) {

        size_t bytes_read = 0;

        esp_err_t ret = i2s_channel_read(
            rx_handle,
            audio_buffer,
            chunk_size * sizeof(int16_t),
            &bytes_read,
            portMAX_DELAY
        );

        if (ret != ESP_OK ||
            bytes_read != chunk_size * sizeof(int16_t)) {
            continue;
        }

        // =================================
        // 7. Remove DC offset
        // =================================

        int64_t chunk_sum = 0;

        for (int i = 0; i < chunk_size; i++) {
            chunk_sum += audio_buffer[i];
        }

        int32_t chunk_mean =
            (int32_t)(chunk_sum / chunk_size);

        if (!dc_initialized) {
            dc_estimate = chunk_mean;
            dc_initialized = true;
        } else {
            dc_estimate +=
                (chunk_mean - dc_estimate) / 16;
        }

        for (int i = 0; i < chunk_size; i++) {

            int32_t sample =
                (int32_t)audio_buffer[i] - dc_estimate;

            if (sample > INT16_MAX) {
                sample = INT16_MAX;
            }

            if (sample < INT16_MIN) {
                sample = INT16_MIN;
            }

            audio_buffer[i] = (int16_t)sample;
        }

        // =================================
        // 8. Calculate audio RMS and peak
        // =================================

        int peak = 0;
        double sum_squares = 0.0;

        for (int i = 0; i < chunk_size; i++) {

            int32_t sample = audio_buffer[i];

            int32_t amplitude =
                sample < 0 ? -sample : sample;

            if (amplitude > peak) {
                peak = amplitude;
            }

            sum_squares +=
                (double)sample * sample;
        }

        double rms =
            sqrt(sum_squares / chunk_size);

        if (peak > max_peak) {
            max_peak = peak;
        }

        if (rms > max_rms) {
            max_rms = rms;
        }

        int64_t now_ms =
            esp_timer_get_time() / 1000;

        // =================================
        // 9. Update recent voice activity
        // =================================

        if (rms >= VOICE_RMS_THRESHOLD) {
            last_voice_time_ms = now_ms;
        }

        bool recent_voice = false;

        if (last_voice_time_ms >= 0) {

            int64_t elapsed =
                now_ms - last_voice_time_ms;

            recent_voice =
                (elapsed >= 0 &&
                 elapsed <= VOICE_HISTORY_MS);
        }

        // =================================
        // 10. Print diagnostics
        // =================================

        diagnostic_count++;

        if (diagnostic_count >= DIAGNOSTIC_CHUNKS) {

            ESP_LOGI(
                TAG,
                "AUDIO: PEAK=%d RMS=%.1f RECENT_VOICE=%s",
                max_peak,
                max_rms,
                recent_voice ? "YES" : "NO"
            );

            diagnostic_count = 0;
            max_peak = 0;
            max_rms = 0.0;
        }

        // =================================
        // 11. MultiNet recognition
        // =================================

        esp_mn_state_t state =
            multinet->detect(
                model_data,
                audio_buffer
            );

        if (state == ESP_MN_STATE_DETECTED) {

            esp_mn_results_t *result =
                multinet->get_results(model_data);

            if (result != NULL && result->num > 0) {

                int command_id =
                    result->command_id[0];

                float probability =
                    result->prob[0];

                ESP_LOGI(
                    TAG,
                    "DETECTED: ID=%d PROB=%.3f RMS=%.1f",
                    command_id,
                    probability,
                    rms
                );

                // =================================
                // 12. Voice Activity Gate
                // =================================

                if (!recent_voice) {

                    ESP_LOGW(
                        TAG,
                        "REJECTED: No recent voice activity"
                    );

                    continue;
                }

                ESP_LOGI(
                    TAG,
                    "ACCEPTED: Command ID = %d",
                    command_id
                );

                switch (command_id) {

                    case 1:
                        ESP_LOGI(TAG, "FORWARD -> F");
                        robot_send('F');
                        break;

                    case 2:
                        ESP_LOGI(TAG, "BACKWARD -> B");
                        robot_send('B');
                        break;

                    case 3:
                    case 7:
                        ESP_LOGI(TAG, "LEFT -> L");
                        robot_send('L');
                        // คงการเล่นเสียง Turning left เดิมไว้
                        break;

                    case 4:
                    case 6:
                        ESP_LOGI(TAG, "RIGHT -> R");
                        robot_send('R');
                        // คงการเล่นเสียง Turning right เดิมไว้
                        break;

                    case 5:
                        ESP_LOGI(TAG, "STOP -> S");
                        robot_send('S');
                        break;

                    case 8:
                        ESP_LOGI(TAG, "AUTO ON -> A");
                        robot_send('A');
                        break;

                    case 9:
                        ESP_LOGI(TAG, "AUTO OFF -> M");
                        robot_send('M');
                        break;

                    default:
                        ESP_LOGW(TAG, "Unknown command");
                        break;
                }

                if (command_id >= 1 && command_id <= 9) {
                    speaker_reply(command_id, rx_handle);
                    // Discard the old voice-activity window after playback.
                    last_voice_time_ms = -1;
                    dc_initialized = false;
                }
            }
        }
    }
}
