/*
 * esp32s3_cam.ino — ESP32-S3 + OV5640 + MAX98357A
 * Version 6 — Theo ESP32_INTEGRATION_SPEC (2)
 *
 * Thư viện cần cài:
 *   - ArduinoWebsockets (by Gil Maimon) — Library Manager
 *   - esp32-camera (có sẵn trong ESP32 Arduino core)
 *
 * Phần cứng:
 *   ESP32-S3-N16R8 | Camera OV5640 | MAX98357A (BCLK=38, WCLK=39, DOUT=40)
 *
 * Không có mic, không có IMU (server dùng IMU giả cố định).
 *
 * Cấu hình: Copy firmware/config.h.example thành firmware/config.h
 * và điền WiFi SSID, password, IP server của bạn.
 */

// ╔══════════════════════════════════════════════════════════════╗
// ║  Credentials — đọc từ config.h (không commit lên Git)       ║
// ╚══════════════════════════════════════════════════════════════╝
#include "../config.h"

static const char* CAM_WS_PATH = "/ws/camera";
static const char* AUDIO_STREAM_PATH = "/stream.wav";

// ─── Includes ───────────────────────────────────────────────────
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ArduinoWebsockets.h>
#include <driver/i2s.h>
#include <math.h>

using namespace websockets;

// ─── Struct WAV Header — phải khai báo trước tất cả functions ────
// (Tránh lỗi Arduino IDE auto-prototype: 'WavInfo does not name a type')
struct WavInfo {
    uint32_t sampleRate;
    uint16_t bitsPerSample;
    uint16_t channels;
    bool valid;
};
// Prototype tường minh
WavInfo parseWavHeader(uint8_t* buf, int len, int* dataOffset);

// ─── Camera Pins (ESP32-S3-N16R8 + OV5640) ──────────────────────
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM     8
#define Y3_GPIO_NUM     9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM  13

// ─── I2S Pins (→ MAX98357A) ──────────────────────────────────────
#define I2S_BCLK 38
#define I2S_WCLK 39
#define I2S_DOUT 40

// ─── Camera Config (theo spec) ───────────────────────────────────
framesize_t g_frame_size  = FRAMESIZE_HQVGA;
#define JPEG_QUALITY       20   // 1–63, thấp = nét hơn (20 = nhỏ hơn, nhẹ mạng)
#define FB_COUNT           2
volatile int g_target_fps = 0;  // 0 = không giới hạn FPS

// ─── WebSocket Camera (ArduinoWebsockets) ─────────────────────────
WebsocketsClient wsCam;
volatile bool cam_ws_ready = false;

// ─── Camera Frame Queue ───────────────────────────────────────────
typedef camera_fb_t* fb_ptr_t;
QueueHandle_t qFrames;

// ─── Stats ────────────────────────────────────────────────────────
volatile unsigned long frame_captured_count = 0;
volatile unsigned long frame_sent_count     = 0;
volatile unsigned long frame_dropped_count  = 0;
volatile unsigned long ws_send_fail_count   = 0;
unsigned long lastStatsTime = 0;

// ─── WAV Stream task handle ───────────────────────────────────────
TaskHandle_t wavTaskHandle = NULL;
volatile bool snapshot_in_progress = false;


// ══════════════════════════════════════════════════════════════════
// I2S — MAX98357A Speaker
// ══════════════════════════════════════════════════════════════════
void initI2S(uint32_t sampleRate = 16000) {
    // Biến static để biết driver đã được cài chưa.
    // chỉ gọi uninstall nếu driver đã cài trước đó — tránh crash lần đầu boot
    static bool i2s_installed = false;
    if (i2s_installed) {
        i2s_driver_uninstall(I2S_NUM_0);
        i2s_installed = false;
    }

    i2s_config_t cfg = {
        .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
        .sample_rate          = sampleRate,
        .bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count        = 4,
        .dma_buf_len          = 256,
        .use_apll             = false,
        .tx_desc_auto_clear   = true,
    };
    i2s_pin_config_t pins = {
        .bck_io_num   = I2S_BCLK,
        .ws_io_num    = I2S_WCLK,
        .data_out_num = I2S_DOUT,
        .data_in_num  = I2S_PIN_NO_CHANGE,
    };

    if (i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL) != ESP_OK) {
        Serial.println("[I2S] INSTALL FAILED!");
        return;
    }
    i2s_set_pin(I2S_NUM_0, &pins);
    i2s_zero_dma_buffer(I2S_NUM_0);
    i2s_installed = true;
    Serial.printf("[I2S] OK — %u Hz\n", sampleRate);
}

void playTestTone() {
    const int N = 1600;
    int16_t* buf = (int16_t*)malloc(N * 2);
    if (!buf) return;
    for (int i = 0; i < N; i++)
        buf[i] = (int16_t)(8000.0f * sinf(2.0f * 3.14159f * 440.0f * i / 16000.0f));
    size_t wr;
    i2s_write(I2S_NUM_0, buf, N * 2, &wr, pdMS_TO_TICKS(500));
    free(buf);
    delay(150);
    i2s_zero_dma_buffer(I2S_NUM_0);
    Serial.println("[I2S] Test tone OK");
}


// ══════════════════════════════════════════════════════════════════
// Camera Init (theo spec)
// ══════════════════════════════════════════════════════════════════
bool init_camera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;  config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;  config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;  config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;  config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;

    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size   = g_frame_size;
    config.jpeg_quality = JPEG_QUALITY;
    config.fb_count     = FB_COUNT;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    config.grab_mode    = CAMERA_GRAB_LATEST;

    if (esp_camera_init(&config) != ESP_OK) {
        Serial.println("[CAM] INIT FAILED!");
        return false;
    }

    // Cài đặt sensor theo spec (2)
    sensor_t* s = esp_camera_sensor_get();
    if (s) {
          s->set_hmirror(s, 1);         // Lật ngang (sửa gương)
        s->set_vflip(s, 0);           // Không lật dọc
        s->set_brightness(s, 0);
        s->set_contrast(s, 1);
        s->set_saturation(s, 1);
        s->set_gain_ctrl(s, 1);
        s->set_exposure_ctrl(s, 1);   // Bật auto exposure để tự điều chỉnh ánh sáng ở độ phân giải mới (HQVGA)
        s->set_whitebal(s, 1);
        s->set_awb_gain(s, 1);
        s->set_aec2(s, 1);     // Exposure value cố định
    }
    Serial.printf("[CAM] OK — VGA %dx%d, quality=%d\n",
                  640, 480, JPEG_QUALITY);
    return true;
}


// ══════════════════════════════════════════════════════════════════
// Frame Queue helpers (theo spec — drop frame cũ nếu queue đầy)
// ══════════════════════════════════════════════════════════════════
inline void enqueue_frame(camera_fb_t* fb) {
    if (!fb) return;
    if (xQueueSend(qFrames, &fb, 0) != pdPASS) {
        // Queue đầy → drop frame cũ nhất
        fb_ptr_t drop = nullptr;
        if (xQueueReceive(qFrames, &drop, 0) == pdPASS) {
            if (drop) {
                esp_camera_fb_return(drop);
                frame_dropped_count++;
            }
        }
        xQueueSend(qFrames, &fb, 0);
    }
}


// ══════════════════════════════════════════════════════════════════
// Task: Camera Capture (theo spec)
// ══════════════════════════════════════════════════════════════════
void taskCamCapture(void*) {
    for (;;) {
        if (snapshot_in_progress) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        if (cam_ws_ready) {
            camera_fb_t* fb = esp_camera_fb_get();
            if (fb) {
                frame_captured_count++;
                if (fb->format != PIXFORMAT_JPEG) {
                    esp_camera_fb_return(fb);
                } else {
                    enqueue_frame(fb);
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(2));
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}


// ══════════════════════════════════════════════════════════════════
// Task: Camera Send qua WebSocket (theo spec)
// ══════════════════════════════════════════════════════════════════
void taskCamSend(void*) {
    static TickType_t lastTick = 0;

    for (;;) {
        fb_ptr_t fb = nullptr;
        if (xQueueReceive(qFrames, &fb, pdMS_TO_TICKS(100)) == pdPASS) {
            if (fb && cam_ws_ready) {
                // FPS throttle
                if (g_target_fps > 0) {
                    const int period_ms = 1000 / g_target_fps;
                    TickType_t now = xTaskGetTickCount();
                    int elapsed = (now - lastTick) * portTICK_PERIOD_MS;
                    if (elapsed < period_ms) {
                        vTaskDelay(pdMS_TO_TICKS(period_ms - elapsed));
                    }
                    lastTick = xTaskGetTickCount();
                }

                unsigned long send_start = millis();
                bool ok = wsCam.sendBinary((const char*)fb->buf, fb->len);
                unsigned long send_time = millis() - send_start;

                if (ok) {
                    frame_sent_count++;
                    if (send_time > 100) {
                        Serial.printf("[CAM-SEND] WARNING: send took %lu ms (size=%u)\n",
                                      send_time, fb->len);
                    }
                } else {
                    ws_send_fail_count++;
                    cam_ws_ready = false;
                    wsCam.close();
                    Serial.println("[CAM-SEND] WS send fail → close, reconnect...");
                }
                esp_camera_fb_return(fb);

            } else if (fb) {
                // WS không sẵn sàng — trả frame về
                esp_camera_fb_return(fb);
            }
        }
    }
}


// ══════════════════════════════════════════════════════════════════
// WAV Stream Task — nhận audio từ /stream.wav và phát I2S
// ══════════════════════════════════════════════════════════════════
WavInfo parseWavHeader(uint8_t* buf, int len, int* dataOffset) {
    WavInfo info = {0, 0, 0, false};
    *dataOffset = -1;

    if (len < 44) return info;
    if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
        Serial.println("[WAV] Không phải RIFF/WAVE");
        return info;
    }

    int pos = 12;
    while (pos + 8 <= len) {
        char chunkId[5] = {0};
        memcpy(chunkId, buf + pos, 4);
        uint32_t chunkSize;
        memcpy(&chunkSize, buf + pos + 4, 4);

        if (strcmp(chunkId, "fmt ") == 0) {
            memcpy(&info.channels,      buf + pos + 10, 2);
            memcpy(&info.sampleRate,    buf + pos + 12, 4);
            memcpy(&info.bitsPerSample, buf + pos + 22, 2);
            Serial.printf("[WAV] fmt: %u Hz, %u bit, %u ch\n",
                          info.sampleRate, info.bitsPerSample, info.channels);
        } else if (strcmp(chunkId, "data") == 0) {
            *dataOffset = pos + 8;
            info.valid = true;
            break;
        }
        pos += 8 + (int)chunkSize;
        if (chunkSize == 0) break;  // Guard
    }
    return info;
}

void wavStreamTask(void*) {
    const int I2S_WRITE_SZ = 1024;
    uint8_t* i2sBuf = (uint8_t*)ps_malloc(I2S_WRITE_SZ);
    if (!i2sBuf) {
        Serial.println("[WAV] ps_malloc thất bại!");
        vTaskDelete(NULL);
        return;
    }

    uint32_t currentSampleRate = 0;

    while (true) {
        Serial.printf("[WAV] Kết nối HTTPS %s%s\n", SERVER_HOST, AUDIO_STREAM_PATH);

        WiFiClientSecure clientSecure;
        WiFiClient clientPlain;
        Client* client = NULL;
        if (SERVER_PORT == 443) {
            clientSecure.setInsecure();
            clientSecure.setTimeout(15);
            client = &clientSecure;
        } else {
            clientPlain.setTimeout(15);
            client = &clientPlain;
        }

        if (!client->connect(SERVER_HOST, SERVER_PORT)) {
            Serial.println("[WAV] Không kết nối được, thử lại 3s...");
            vTaskDelay(pdMS_TO_TICKS(3000));
            continue;
        }

        // HTTP GET
        client->printf(
            "GET %s HTTP/1.1\r\n"
            "Host: %s\r\n"
            "Connection: keep-alive\r\n"
            "ngrok-skip-browser-warning: true\r\n"
            "Accept: */*\r\n"
            "\r\n",
            AUDIO_STREAM_PATH, SERVER_HOST
        );

        // Đọc status line
        String status = client->readStringUntil('\n');
        Serial.printf("[WAV] HTTP: %s", status.c_str());
        if (status.indexOf("200") < 0) {
            Serial.println("[WAV] Không phải 200, retry 2s...");
            client->stop();
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        // Đọc hết header HTTP
        while (client->connected()) {
            String line = client->readStringUntil('\n');
            if (line == "\r" || line.length() == 0) break;
        }

        // Đọc WAV header (tối đa 512 bytes)
        uint8_t wavBuf[512];
        int headerRead = 0;
        unsigned long t0 = millis();
        while (headerRead < 44 && millis() - t0 < 5000) {
            if (client->available()) {
                int r = client->read(wavBuf + headerRead, sizeof(wavBuf) - headerRead);
                if (r > 0) headerRead += r;
            } else {
                vTaskDelay(pdMS_TO_TICKS(5));
            }
        }

        if (headerRead < 44) {
            Serial.println("[WAV] Không đọc được WAV header, retry...");
            client->stop();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        int dataOffset = -1;
        WavInfo info = parseWavHeader(wavBuf, headerRead, &dataOffset);
        if (!info.valid) {
            Serial.println("[WAV] WAV header không hợp lệ, retry...");
            client->stop();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        // Đổi sample rate I2S nếu cần
        if (info.sampleRate != currentSampleRate) {
            currentSampleRate = info.sampleRate;
            initI2S(currentSampleRate);
        }

        // Phần còn lại trong wavBuf sau data offset → phát trước
        if (dataOffset >= 0 && dataOffset < headerRead) {
            int leftover = headerRead - dataOffset;
            size_t wr;
            i2s_write(I2S_NUM_0, wavBuf + dataOffset, leftover, &wr, pdMS_TO_TICKS(100));
        }

        Serial.println("[WAV] ✓ Đang stream audio...");

        // Stream PCM → I2S (không block, yield thường xuyên)
        while (client->connected()) {
            int avail = client->available();
            if (avail > 0) {
                int toRead = min(avail, I2S_WRITE_SZ);
                int r = client->read(i2sBuf, toRead);
                if (r > 0) {
                    size_t written;
                    i2s_write(I2S_NUM_0, i2sBuf, r, &written, pdMS_TO_TICKS(200));
                } else if (r < 0) {
                    Serial.println("[WAV] Lỗi read");
                    break;
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(5));
            }
        }

        client->stop();
        i2s_zero_dma_buffer(I2S_NUM_0);
        Serial.println("[WAV] Stream dừng, reconnect sau 500ms...");
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    free(i2sBuf);
    vTaskDelete(NULL);
}


// ══════════════════════════════════════════════════════════════════
// WebSocket Camera Callbacks (ArduinoWebsockets)
// ══════════════════════════════════════════════════════════════════
void onCamMessage(WebsocketsMessage msg) {
    if (msg.isText()) {
        String cmd = msg.data();
        Serial.printf("[CAM-WS] Lệnh: %s\n", cmd.c_str());

        if (cmd.startsWith("SET:FRAMESIZE=")) {
            String fs = cmd.substring(14);
            sensor_t* s = esp_camera_sensor_get();
            if (s) {
                framesize_t newFs = FRAMESIZE_VGA;
                if      (fs == "QVGA") newFs = FRAMESIZE_QVGA;
                else if (fs == "VGA")  newFs = FRAMESIZE_VGA;
                else if (fs == "SVGA") newFs = FRAMESIZE_SVGA;
                else if (fs == "XGA")  newFs = FRAMESIZE_XGA;
                s->set_framesize(s, newFs);
                g_frame_size = newFs;
                Serial.printf("[CAM] Đổi framesize → %s\n", fs.c_str());
            }
        } else if (cmd.startsWith("SET:QUALITY=")) {
            int q = cmd.substring(12).toInt();
            if (q >= 5 && q <= 63) {
                sensor_t* s = esp_camera_sensor_get();
                if (s) s->set_quality(s, q);
                Serial.printf("[CAM] Đổi quality → %d\n", q);
            }
        } else if (cmd.startsWith("SET:FPS=")) {
            int fps = cmd.substring(8).toInt();
            if (fps >= 0 && fps <= 60) {
                g_target_fps = fps;
                Serial.printf("[CAM] Đổi FPS → %d\n", fps);
            }
        } else if (cmd == "SNAP:HQ") {
            Serial.println("[CAM] SNAP:HQ bỏ qua (không cần)");
        }
    }
}

void onCamEvent(WebsocketsEvent event, String data) {
    if (event == WebsocketsEvent::ConnectionOpened) {
        cam_ws_ready = true;
        Serial.println("[CAM-WS] ✓ Kết nối server OK!");
    } else if (event == WebsocketsEvent::ConnectionClosed) {
        cam_ws_ready = false;
        Serial.println("[CAM-WS] ✗ Ngắt kết nối. Sẽ reconnect...");
    } else if (event == WebsocketsEvent::GotPing) {
        wsCam.pong();
    }
}


// ══════════════════════════════════════════════════════════════════
// Setup
// ══════════════════════════════════════════════════════════════════
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n================================================");
    Serial.println("  ESP32-S3 v6 — Ngrok + ArduinoWebsockets");
    Serial.println("================================================\n");

    if (psramFound()) {
        Serial.printf("[PSRAM] %.2f MB\n", ESP.getFreePsram() / 1048576.0f);
    } else {
        Serial.println("[PSRAM] ✗ Không có PSRAM!");
    }

    // I2S init (không phát test tone trong setup — chỉ cài driver)
    initI2S(16000);
    // playTestTone() được gọi trong wavStreamTask sau khi I2S sẵn sàng

    // WiFi
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("[WiFi] Kết nối %s", WIFI_SSID);
    int retries = 0;
    while (WiFi.status() != WL_CONNECTED && retries++ < 40) {
        delay(500);
        Serial.print(".");
    }
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("\n[WiFi] THẤT BẠI! Restart...");
        ESP.restart();
    }
    Serial.printf("\n[WiFi] ✓ IP: %s | RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());

    // Camera
    if (!init_camera()) {
        Serial.println("[CAM] THẤT BẠI! Restart...");
        delay(3000);
        ESP.restart();
    }

    // WebSocket Camera setup
    wsCam.onMessage(onCamMessage);
    wsCam.onEvent(onCamEvent);
    wsCam.setInsecure();  // Dùng với ngrok (CA public)
    // Header quan trọng — tránh ngrok redirect trang cảnh báo
    wsCam.addHeader("ngrok-skip-browser-warning", "true");

    // Frame queue (queue nhỏ 3 — bỏ cũ giữ mới, theo spec)
    qFrames = xQueueCreate(3, sizeof(fb_ptr_t));

    // Task Capture — Core 0, priority 2
    xTaskCreatePinnedToCore(taskCamCapture, "camCap", 4096, NULL, 2, NULL, 0);
    // Task Send — Core 0, priority 1
    xTaskCreatePinnedToCore(taskCamSend,    "camSend", 4096, NULL, 1, NULL, 0);
    // Task WAV Stream — Core 1, priority 3 (cao nhất để audio không bị đứt)
    xTaskCreatePinnedToCore(wavStreamTask,  "wavStream", 12288, NULL, 3, &wavTaskHandle, 1);

    lastStatsTime = millis();
    Serial.println("[READY] Hệ thống sẵn sàng!\n");
}


// ══════════════════════════════════════════════════════════════════
// Main Loop — poll WS + reconnect (theo spec)
// ══════════════════════════════════════════════════════════════════
void loop() {
    // Reconnect camera WebSocket nếu mất
    if (!wsCam.available()) {
        cam_ws_ready = false;
        char wsUrl[128];
        if (SERVER_PORT == 443) {
            snprintf(wsUrl, sizeof(wsUrl), "wss://%s%s", SERVER_HOST, CAM_WS_PATH);
        } else {
            snprintf(wsUrl, sizeof(wsUrl), "ws://%s:%u%s", SERVER_HOST, SERVER_PORT, CAM_WS_PATH);
        }
        Serial.printf("[WS-CAM] Kết nối tới %s\n", wsUrl);
        if (wsCam.connect(wsUrl)) {
            Serial.println("[WS-CAM] Connected!");
        } else {
            Serial.println("[WS-CAM] Thất bại, retry 1s...");
            delay(1000);
        }
    }

    wsCam.poll();  // Xử lý incoming messages (lệnh SET:xxx)

    // WiFi watchdog
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[WiFi] Mất kết nối, reconnect...");
        WiFi.reconnect();
        delay(3000);
    }

    // Print stats mỗi 15 giây
    if (millis() - lastStatsTime > 15000) {
        Serial.printf("[STATS] cap=%lu sent=%lu drop=%lu fail=%lu | "
                      "Heap=%uKB PSRAM=%uKB RSSI=%ddBm\n",
                      frame_captured_count, frame_sent_count,
                      frame_dropped_count, ws_send_fail_count,
                      ESP.getFreeHeap() / 1024,
                      ESP.getFreePsram() / 1024,
                      WiFi.RSSI());
        lastStatsTime = millis();
    }

    delay(5);  // Nhường CPU — tăng từ 2ms lên 5ms để giảm tải
}
