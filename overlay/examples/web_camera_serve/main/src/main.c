/*
 * Copyright 2022-2023 Morse Micro
 *
 * This file is licensed under terms that can be found in the LICENSE.md file in the root
 * directory of the Morse Micro IoT SDK software package.
 */

/**
 * @file
 * @brief Throughput measurement using iperf.
 *
 * The Iperf parameters are specified using the defines in the file. Additional defines in
 * @c loadconfig.c and @c mm_app_common.c are used to configure the network stack and WLAN
 * interface.
 *
 * @note It is assumed that you have followed the steps in the @ref GETTING_STARTED guide and are
 * therefore familiar with how to build, flash, and monitor an application using the MM-IoT-SDK
 * framework.
 *
 * This file demonstrates how to run iperf using the Morse Micro WLAN API.
 */


#include <endian.h>
#include <string.h>
#include <stdlib.h>
#include <limits.h>
#include "mmosal.h"
#include "mmwlan.h"
#include "mmipal.h"

#include "mm_app_common.h"
#include "mm_app_loadconfig.h"

#include <esp_system.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2s_pdm.h"
#include "esp_log.h"
#include "esp_camera.h"
#include "esp_camera_af.h"
#include "esp_timer.h"
#include "esp_private/esp_clk.h"
#include "esp_http_server.h"

#if __has_include("local_config.h")
#include "local_config.h"
#endif

#ifndef CAMERA_FRAME_SIZE
#define CAMERA_FRAME_SIZE FRAMESIZE_QVGA
#endif

#ifndef CAMERA_PROBE_ONLY
#define CAMERA_PROBE_ONLY 1
#endif

static SemaphoreHandle_t sensor_lock;
static SemaphoreHandle_t audio_client_lock;
static i2s_chan_handle_t microphone_rx;
static portMUX_TYPE stats_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t last_frame_bytes;
static uint32_t last_send_ms;
static int current_quality = 10;
static uint16_t camera_pid;
static const char *autofocus_status = "unavailable";
static uint8_t connected_bssid[MMWLAN_MAC_ADDR_LEN];
static uint32_t observed_frequency_hz;
static uint8_t observed_channel;
static uint8_t observed_width_mhz;

static void channel_scan_result(const struct mmwlan_scan_result *result, void *arg)
{
    (void)arg;
    if (memcmp(result->bssid, connected_bssid, sizeof(connected_bssid)) != 0) return;

    const struct mmwlan_s1g_channel_list *channels = load_channel_list();
    uint8_t channel = 0;
    for (unsigned i = 0; i < channels->num_channels; i++) {
        const struct mmwlan_s1g_channel *entry = &channels->channels[i];
        if (entry->centre_freq_hz == result->channel_freq_hz && entry->bw_mhz == result->bw_mhz) {
            channel = entry->s1g_chan_num;
            break;
        }
    }
    portENTER_CRITICAL(&stats_lock);
    observed_frequency_hz = result->channel_freq_hz;
    observed_channel = channel;
    observed_width_mhz = result->op_bw_mhz;
    portEXIT_CRITICAL(&stats_lock);
}

static void channel_scan_complete(enum mmwlan_scan_state state, void *arg)
{
    (void)arg;
    if (state != MMWLAN_SCAN_SUCCESSFUL) {
        ESP_LOGW("channel_scan", "Channel scan did not complete");
    }
}

static void start_channel_scan(void)
{
    if (mmwlan_get_bssid(connected_bssid) != MMWLAN_SUCCESS) return;
    struct mmwlan_scan_req request = MMWLAN_SCAN_REQ_INIT;
    request.scan_rx_cb = channel_scan_result;
    request.scan_complete_cb = channel_scan_complete;
    if (mmwlan_scan_request(&request) != MMWLAN_SUCCESS) {
        ESP_LOGW("channel_scan", "Unable to scan the connected access point");
    }
}


static const char *TAG = "esp32-cam Webserver";

#define PART_BOUNDARY "123456789000000000000987654321"
static const char stream_content_type[] = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char stream_part_header[] = "\r\n--" PART_BOUNDARY
    "\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n";
extern const unsigned char portal_html_start[] asm("_binary_portal_html_start");
extern const unsigned char portal_html_end[] asm("_binary_portal_html_end");

#define CONFIG_XCLK_FREQ 10000000
#define AUDIO_SAMPLE_RATE 16000
#define AUDIO_BUFFER_BYTES 1024

static esp_err_t init_microphone(void)
{
    i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    esp_err_t result = i2s_new_channel(&channel_config, NULL, &microphone_rx);
    if (result != ESP_OK) return result;

    i2s_pdm_rx_config_t microphone_config = {
        .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .clk = GPIO_NUM_42,
            .din = GPIO_NUM_41,
            .invert_flags.clk_inv = false,
        },
    };
    result = i2s_channel_init_pdm_rx_mode(microphone_rx, &microphone_config);
    if (result != ESP_OK) {
        i2s_del_channel(microphone_rx);
        microphone_rx = NULL;
    }
    return result;
}

static esp_err_t audio_stream_handler(httpd_req_t *req)
{
    if (xSemaphoreTake(audio_client_lock, 0) != pdTRUE) {
        httpd_resp_send_err(req, HTTPD_503_SERVICE_UNAVAILABLE, "Audio stream already in use");
        return ESP_FAIL;
    }

    esp_err_t result = i2s_channel_enable(microphone_rx);
    if (result != ESP_OK) {
        xSemaphoreGive(audio_client_lock);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Microphone unavailable");
        return result;
    }

    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Audio-Format", "pcm_s16le;rate=16000;channels=1");
    uint8_t audio_buffer[AUDIO_BUFFER_BYTES];
    while (true) {
        size_t bytes_read = 0;
        result = i2s_channel_read(microphone_rx, audio_buffer, sizeof(audio_buffer), &bytes_read, 1000);
        if (result != ESP_OK || bytes_read == 0) break;
        result = httpd_resp_send_chunk(req, (const char *)audio_buffer, bytes_read);
        if (result != ESP_OK) break;
    }
    i2s_channel_disable(microphone_rx);
    httpd_resp_send_chunk(req, NULL, 0);
    xSemaphoreGive(audio_client_lock);
    return result;
}

static esp_err_t init_camera(void)
{
    camera_config_t camera_config = {
        .pin_pwdn  = -1,
        .pin_reset = -1,
        .pin_xclk = 10,
        .pin_sccb_sda = 40,
        .pin_sccb_scl = 39,

        .pin_d7 = 48,
        .pin_d6 = 11,
        .pin_d5 = 12,
        .pin_d4 = 14,
        .pin_d3 = 16,
        .pin_d2 = 18,
        .pin_d1 = 17,
        .pin_d0 = 15,
        .pin_vsync = 38,
        .pin_href = 47,
        .pin_pclk = 13,

        .xclk_freq_hz = CONFIG_XCLK_FREQ,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_VGA,

        .jpeg_quality = 10,
        .fb_count = 1,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY};//CAMERA_GRAB_LATEST. Sets when buffers should be filled
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK)
    {
        return err;
    }
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != NULL)
    {
        camera_pid = sensor->id.PID;
        ESP_LOGI(TAG, "Camera sensor PID: 0x%04x", camera_pid);
        if (esp_camera_af_is_supported(sensor)) {
            esp_camera_af_config_t af_config = {
                .mode = ESP_CAMERA_AF_MODE_AUTO,
                .timeout_ms = CONFIG_CAMERA_AF_DEFAULT_TIMEOUT_MS,
            };
            esp_err_t af_result = esp_camera_af_init(sensor, &af_config);
            if (af_result == ESP_OK) {
                autofocus_status = "continuous";
                ESP_LOGI(TAG, "Continuous autofocus enabled");
            } else {
                autofocus_status = "initialization failed";
                ESP_LOGW(TAG, "Autofocus initialization failed: %s", esp_err_to_name(af_result));
            }
        }
    }
    return ESP_OK;
}


esp_err_t jpg_stream_httpd_handler(httpd_req_t *req){
    char query[160] = {0};
    char size[12];
    char value[16];
    int fps_limit = 10;
    int quality = 15;
    bool adaptive = false;
    framesize_t requested_size = CAMERA_FRAME_SIZE;
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "size", size, sizeof(size)) == ESP_OK) {
        if (strcmp(size, "qvga") == 0) requested_size = FRAMESIZE_QVGA;
        else if (strcmp(size, "vga") == 0) requested_size = FRAMESIZE_VGA;
        else {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use size=qvga or size=vga");
            return ESP_FAIL;
        }
    }
    if (query[0] && httpd_query_key_value(query, "fps", value, sizeof(value)) == ESP_OK) {
        char *end;
        long parsed = strtol(value, &end, 10);
        if (*value == '\0' || *end != '\0' || parsed < 1 || parsed > 30) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "fps must be 1 to 30");
            return ESP_FAIL;
        }
        fps_limit = (int)parsed;
    }
    if (query[0] && httpd_query_key_value(query, "quality", value, sizeof(value)) == ESP_OK) {
        char *end;
        long parsed = strtol(value, &end, 10);
        if (*value == '\0' || *end != '\0' || parsed < 10 || parsed > 40) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "quality must be 10 to 40");
            return ESP_FAIL;
        }
        quality = (int)parsed;
    }
    if (query[0] && httpd_query_key_value(query, "adaptive", value, sizeof(value)) == ESP_OK) {
        if (strcmp(value, "1") == 0) adaptive = true;
        else if (strcmp(value, "0") != 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "adaptive must be 0 or 1");
            return ESP_FAIL;
        }
    }
    int base_quality = quality;
    int slow_frames = 0;
    int fast_frames = 0;
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera unavailable");
        return ESP_FAIL;
    }
    xSemaphoreTake(sensor_lock, portMAX_DELAY);
    int setup_result = sensor->set_quality(sensor, quality);
    if (setup_result == 0) setup_result = sensor->set_framesize(sensor, requested_size);
    xSemaphoreGive(sensor_lock);
    if (setup_result != 0) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera resolution change failed");
        return ESP_FAIL;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    ESP_LOGI(TAG, "Stream resolution: %s", requested_size == FRAMESIZE_VGA ? "640x480" : "320x240");
    const int64_t budget_us = 1000000 / fps_limit;
    esp_err_t res = httpd_resp_set_type(req, stream_content_type);
    if (res != ESP_OK) {
        return res;
    }

    while (true) {
        int64_t frame_start = esp_timer_get_time();
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Camera capture failed");
            res = ESP_FAIL;
            break;
        }
        size_t jpeg_length = fb->len;
        uint8_t *jpeg = fb->buf;
        bool needs_conversion = fb->format != PIXFORMAT_JPEG;
        if (needs_conversion && !frame2jpg(fb, 80, &jpeg, &jpeg_length)) {
            ESP_LOGE(TAG, "JPEG compression failed");
            esp_camera_fb_return(fb);
            res = ESP_FAIL;
            break;
        }

        // Allow room for the longest decimal size_t in place of %zu.
        char header[sizeof(stream_part_header) + 3 * sizeof(size_t)];
        int header_length = snprintf(header, sizeof(header), stream_part_header, jpeg_length);
        int64_t send_start = esp_timer_get_time();
        if (header_length < 0 || (size_t)header_length >= sizeof(header)) {
            res = ESP_FAIL;
        } else {
            res = httpd_resp_send_chunk(req, header, header_length);
            if (res == ESP_OK) {
                res = httpd_resp_send_chunk(req, (const char *)jpeg, jpeg_length);
            }
        }
        if (needs_conversion) {
            free(jpeg);
        }
        esp_camera_fb_return(fb);
        if (res != ESP_OK) {
            break;
        }
        int64_t send_us = esp_timer_get_time() - send_start;
        portENTER_CRITICAL(&stats_lock);
        last_frame_bytes = jpeg_length;
        last_send_ms = send_us / 1000;
        current_quality = quality;
        portEXIT_CRITICAL(&stats_lock);

        if (adaptive) {
            if (send_us > budget_us) {
                slow_frames++;
                fast_frames = 0;
            } else if (send_us < budget_us / 2) {
                fast_frames++;
                slow_frames = 0;
            } else {
                slow_frames = 0;
                fast_frames = 0;
            }
            int next_quality = quality;
            if (slow_frames >= 5 && quality < 40) {
                next_quality = quality + 2;
                if (next_quality > 40) next_quality = 40;
                slow_frames = 0;
            } else if (fast_frames >= 30 && quality > base_quality) {
                next_quality = quality - 1;
                fast_frames = 0;
            }
            if (next_quality != quality) {
                xSemaphoreTake(sensor_lock, portMAX_DELAY);
                int result = sensor->set_quality(sensor, next_quality);
                xSemaphoreGive(sensor_lock);
                if (result == 0) quality = next_quality;
            }
        }
        int64_t remaining_us = budget_us - (esp_timer_get_time() - frame_start);
        if (remaining_us > 0) {
            TickType_t delay = pdMS_TO_TICKS((remaining_us + 999) / 1000);
            vTaskDelay(delay > 0 ? delay : 1);
        }
    }

    return res;
}

static esp_err_t portal_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)portal_html_start,
                           portal_html_end - portal_html_start);
}

static esp_err_t stats_handler(httpd_req_t *req)
{
    uint32_t frame_bytes, send_ms, frequency_hz;
    uint8_t channel, width_mhz;
    int quality;
    portENTER_CRITICAL(&stats_lock);
    frame_bytes = last_frame_bytes;
    send_ms = last_send_ms;
    quality = current_quality;
    frequency_hz = observed_frequency_hz;
    channel = observed_channel;
    width_mhz = observed_width_mhz;
    portEXIT_CRITICAL(&stats_lock);

    int32_t rssi = mmwlan_get_rssi();
    struct mmwlan_rc_stats *rates = mmwlan_get_rc_stats();
    uint64_t sent = 0, success = 0;
    uint32_t busiest = 0, rate_info = 0;
    bool has_rate = false;
    if (rates != NULL) {
        for (uint32_t i = 0; i < rates->n_entries; i++) {
            if (rates->total_sent[i] > busiest) {
                busiest = rates->total_sent[i];
                rate_info = rates->rate_info[i];
                has_rate = true;
            }
            sent += rates->total_sent[i];
            success += rates->total_success[i];
        }
        mmwlan_free_rc_stats(rates);
    }
    char rate_json[80] = "null";
    if (has_rate) {
        unsigned bandwidth_code = (rate_info >> MMWLAN_RC_STATS_RATE_INFO_BW_OFFSET) & 0xf;
        unsigned mcs = (rate_info >> MMWLAN_RC_STATS_RATE_INFO_RATE_OFFSET) & 0xf;
        unsigned guard = (rate_info >> MMWLAN_RC_STATS_RATE_INFO_GUARD_OFFSET) & 1;
        if (bandwidth_code <= 3) {
            snprintf(rate_json, sizeof(rate_json),
                     "{\"bandwidth_mhz\":%u,\"mcs\":%u,\"short_guard\":%s}",
                     1U << bandwidth_code, mcs, guard ? "true" : "false");
        }
    }
    char json[400];
    if (rssi == INT32_MIN) {
        snprintf(json, sizeof(json),
                 "{\"rssi\":null,\"frame_bytes\":%lu,\"send_ms\":%lu,\"quality\":%d,\"tx_sent\":%llu,\"tx_success\":%llu,\"rate\":%s,\"channel\":%u,\"frequency_hz\":%lu,\"width_mhz\":%u,\"cpu_mhz\":%u,\"camera_mhz\":%u,\"sensor_pid\":%u,\"autofocus\":\"%s\"}",
                 (unsigned long)frame_bytes, (unsigned long)send_ms, quality, sent, success, rate_json, (unsigned)channel, (unsigned long)frequency_hz, (unsigned)width_mhz,
                 (unsigned)(esp_clk_cpu_freq() / 1000000), (unsigned)(CONFIG_XCLK_FREQ / 1000000), (unsigned)camera_pid, autofocus_status);
    } else {
        snprintf(json, sizeof(json),
                 "{\"rssi\":%ld,\"frame_bytes\":%lu,\"send_ms\":%lu,\"quality\":%d,\"tx_sent\":%llu,\"tx_success\":%llu,\"rate\":%s,\"channel\":%u,\"frequency_hz\":%lu,\"width_mhz\":%u,\"cpu_mhz\":%u,\"camera_mhz\":%u,\"sensor_pid\":%u,\"autofocus\":\"%s\"}",
                 (long)rssi, (unsigned long)frame_bytes, (unsigned long)send_ms, quality, sent, success, rate_json, (unsigned)channel, (unsigned long)frequency_hz, (unsigned)width_mhz,
                 (unsigned)(esp_clk_cpu_freq() / 1000000), (unsigned)(CONFIG_XCLK_FREQ / 1000000), (unsigned)camera_pid, autofocus_status);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t controls_handler(httpd_req_t *req)
{
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera unavailable");
        return ESP_FAIL;
    }

    if (req->method == HTTP_POST) {
        char query[96], name[24], value[12];
        if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
            httpd_query_key_value(query, "setting", name, sizeof(name)) != ESP_OK ||
            httpd_query_key_value(query, "value", value, sizeof(value)) != ESP_OK) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing setting or value");
            return ESP_FAIL;
        }
        char *end;
        long parsed = strtol(value, &end, 10);
        if (*value == '\0' || *end != '\0') {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid value");
            return ESP_FAIL;
        }

        int (*setter)(sensor_t *, int) = NULL;
        int min = -2, max = 2;
        if (strcmp(name, "brightness") == 0) setter = sensor->set_brightness;
        else if (strcmp(name, "contrast") == 0) setter = sensor->set_contrast;
        else if (strcmp(name, "saturation") == 0) setter = sensor->set_saturation;
        else if (strcmp(name, "exposure") == 0) setter = sensor->set_ae_level;
        else if (strcmp(name, "mirror") == 0) { setter = sensor->set_hmirror; min = 0; max = 1; }
        else if (strcmp(name, "flip") == 0) { setter = sensor->set_vflip; min = 0; max = 1; }
        else if (strcmp(name, "white_balance") == 0) { setter = sensor->set_whitebal; min = 0; max = 1; }
        else if (strcmp(name, "auto_exposure") == 0) { setter = sensor->set_exposure_ctrl; min = 0; max = 1; }
        else {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown setting");
            return ESP_FAIL;
        }
        if (parsed < min || parsed > max) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Value out of range");
            return ESP_FAIL;
        }
        if (setter == NULL) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Setting unavailable");
            return ESP_FAIL;
        }
        xSemaphoreTake(sensor_lock, portMAX_DELAY);
        int result = setter(sensor, (int)parsed);
        xSemaphoreGive(sensor_lock);
        if (result != 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera rejected setting");
            return ESP_FAIL;
        }
    }

    xSemaphoreTake(sensor_lock, portMAX_DELAY);
    camera_status_t status = sensor->status;
    xSemaphoreGive(sensor_lock);
    char json[256];
    snprintf(json, sizeof(json),
             "{\"brightness\":%d,\"contrast\":%d,\"saturation\":%d,\"exposure\":%d,\"mirror\":%u,\"flip\":%u,\"white_balance\":%u,\"auto_exposure\":%u}",
             status.brightness, status.contrast, status.saturation, status.ae_level,
             status.hmirror, status.vflip, status.awb, status.aec);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static const httpd_uri_t controls_get_uri = {
    .uri = "/controls",
    .method = HTTP_GET,
    .handler = controls_handler
};

static const httpd_uri_t controls_post_uri = {
    .uri = "/controls",
    .method = HTTP_POST,
    .handler = controls_handler
};

static const httpd_uri_t stats_uri = {
    .uri = "/stats",
    .method = HTTP_GET,
    .handler = stats_handler
};

static const httpd_uri_t portal_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = portal_handler,
    .user_ctx = NULL
};

httpd_uri_t uri_get = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = jpg_stream_httpd_handler,
    .user_ctx = NULL};
static const httpd_uri_t audio_uri = {
    .uri = "/audio",
    .method = HTTP_GET,
    .handler = audio_stream_handler,
};
httpd_handle_t setup_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_open_sockets = 5;
    config.lru_purge_enable = true;
    httpd_handle_t stream_httpd = NULL;
    httpd_handle_t portal_httpd = NULL;

    if (httpd_start(&portal_httpd, &config) != ESP_OK ||
        httpd_register_uri_handler(portal_httpd, &portal_uri) != ESP_OK ||
        httpd_register_uri_handler(portal_httpd, &stats_uri) != ESP_OK ||
        httpd_register_uri_handler(portal_httpd, &controls_get_uri) != ESP_OK ||
        httpd_register_uri_handler(portal_httpd, &controls_post_uri) != ESP_OK) {
        return NULL;
    }
    config.server_port++;
    config.ctrl_port++;
    if (httpd_start(&stream_httpd, &config) != ESP_OK ||
        httpd_register_uri_handler(stream_httpd, &uri_get) != ESP_OK ||
        httpd_register_uri_handler(stream_httpd, &audio_uri) != ESP_OK) {
        if (stream_httpd) httpd_stop(stream_httpd);
        httpd_stop(portal_httpd);
        return NULL;
    }

    return stream_httpd;
}

/**
 * Main entry point to the application. This will be invoked in a thread once operating system
 * and hardware initialization has completed. It may return, but it does not have to.
 */
void app_main(void)
{
    esp_err_t err;
    
    sensor_lock = xSemaphoreCreateMutex();
    audio_client_lock = xSemaphoreCreateMutex();
    if (sensor_lock == NULL || audio_client_lock == NULL) {
        ESP_LOGE(TAG, "Unable to create device locks");
        return;
    }
    printf("\n\nWeb Camera Serve Demo (Built " __DATE__ " " __TIME__ ")\n\n");
    err = init_camera();
    if (err != ESP_OK)
    {
        printf("Camera init failed: %s\n", esp_err_to_name(err));
        return;
    }

#if CAMERA_PROBE_ONLY
    ESP_LOGI(TAG, "Camera probe-only build; HaLow is not started");
    return;
#else
    /* Initialize and connect to Wi-Fi HaLow; blocks until connected. */
    app_wlan_init();
    app_wlan_start();

    err = init_microphone();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PDM microphone initialization failed: %s", esp_err_to_name(err));
        return;
    }
    
    esp_event_loop_create_default(); //httpd use event loop

    
    if (setup_server() == NULL) {
        ESP_LOGE(TAG, "HTTP server startup failed");
        return;
    }
    ESP_LOGI(TAG, "ESP32 CAM Web Server is up and running\n");
    start_channel_scan();
    
    while(1) {
        app_wlan_arp_send();
        vTaskDelay(5000/portTICK_PERIOD_MS); //Tell the router that the device is online.
    }
#endif
}
