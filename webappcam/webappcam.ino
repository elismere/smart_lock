#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include "FS.h"
#include "SD_MMC.h"
#include "HardwareSerial.h"
#include <rom/crc.h> 
#include "esp_log.h" 

// ===========================
// Select camera model pins
// IMPORTANT: You must ensure this file (or your pins) matches your ESP32-S3-CAM board!
// ===========================
#include "camera_pins.h" 

// ===========================
// Enter your WiFi credentials
// ===========================
const char *ssid = "Hello";
const char *password = "motngaybennhau";

// ------------------------------------
// --- CUSTOM SECURITY CONFIGURATION ---
// ------------------------------------

// UART/Serial Communication Settings
#define UART_BAUD_RATE 38400 
#define UART_TX_PIN  GPIO_NUM_21 // ESP32 TX (To STM32 RX)
#define UART_RX_PIN GPIO_NUM_47 // ESP32 RX (From STM32 TX - if needed)

// Command Strings (Shared with STM32 code)
const String CMD_UNLOCK = "CMD:UNLOCK_DOOR\n";
const String CMD_ATTEMPT = "NOTIFY:ATTEMPT_UNAUTH\n";

// Motion Detection Settings
#define MOTION_THRESHOLD 1500 
#define NUM_FRAMES_TO_RECORD 200 // Reduced frames for practical clip length/size
#define MAX_RECORDING_SIZE (2 * 1024 * 1024) // Max 2MB clip size 

// --- Global Variables ---
#define TAG "STREAM_HANDLER" // For logging in stream handler
httpd_handle_t server = NULL;
size_t last_frame_size = 0; 
long last_motion_detection = 0;
volatile bool is_recording = false; // Added 'volatile' for multi-core/interrupt safety
int period = 1000;
unsigned long time_now = 0;

// ------------------------------
// --- FUNCTION PROTOTYPES ---
// ------------------------------

void startCameraServer();
void setupLedFlash();

// Custom core functions
void send_uart_command(const String& command);
void handle_unlock_request(bool authorized);
void detect_and_record_motion();

// Web Server Handlers
esp_err_t index_handler(httpd_req_t *req);
esp_err_t unlock_handler(httpd_req_t *req);
esp_err_t file_list_handler(httpd_req_t *req);
esp_err_t download_handler(httpd_req_t *req);
esp_err_t camera_stream_handler(httpd_req_t *req);
// frame2jpg prototype removed - logic is now inside camera_stream_handler

// ------------------------------------------------------------------------
// --- CALLBACK FUNCTION FOR JPEG CHUNKING ---
// ------------------------------------------------------------------------

/**
 * @brief Callback function used by fmt2jpg_cb to send JPEG data chunks.
 * This sends the data directly to the client via the HTTP response chunks.
 * @param arg httpd_req_t pointer (the request context).
 * @param data The chunk of JPEG data.
 * @param len The length of the data chunk.
 * @return The length processed (len) on success, or 0 to stop conversion on error.
 */
static size_t jpg_chunking_cb(void *arg, size_t index, const void *data, size_t len) {
    httpd_req_t *req = (httpd_req_t *)arg;
    
    if (data != NULL) {
        if (httpd_resp_send_chunk(req, (const char *)data, len) != ESP_OK) {
            return 0; // Stop conversion on chunk send failure
        }
    }
    return len; 
}


// ------------------------------------------------------------------------
// --- SETUP FUNCTION ---
// ------------------------------------------------------------------------

void setup() {
    Serial.begin(115200);
    Serial.setDebugOutput(true);

    // 1. Initialize UART for STM32
    Serial2.begin(UART_BAUD_RATE, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    Serial.printf("UART initialized on TX:%d, RX:%d\n", UART_TX_PIN, UART_TX_PIN);
    
    // 2. Initialize SD Card
    if (!SD_MMC.begin()) {
        Serial.println("SD Card Mount Failed! Clip recording will not work.");
    } else {
        Serial.println("SD Card Initialized.");
    }

    // 3. Camera Configuration
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.frame_size = FRAMESIZE_UXGA;
    config.pixel_format = PIXFORMAT_RGB565;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.jpeg_quality = 12;
    config.fb_count = 1;

    if (config.pixel_format == PIXFORMAT_RGB565) {
        if (psramFound()) {
            config.jpeg_quality = 10;
            config.fb_count = 2;
            config.grab_mode = CAMERA_GRAB_LATEST;
        } else {
            config.frame_size = FRAMESIZE_SVGA;
            config.fb_location = CAMERA_FB_IN_DRAM;
        }
    } else {
        config.frame_size = FRAMESIZE_240X240;
#if CONFIG_IDF_TARGET_ESP32S3
        config.fb_count = 2;
#endif
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x", err);
        return;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s->id.PID == OV3660_PID) {
        s->set_vflip(s, 1);
        s->set_brightness(s, 1);
        s->set_saturation(s, -2);
    }
    if (config.pixel_format == PIXFORMAT_JPEG) {
        s->set_framesize(s, FRAMESIZE_QVGA);
    }

// Setup LED FLash
#if defined(LED_GPIO_NUM)
    setupLedFlash();
#endif

    // 4. WiFi Connection
    WiFi.begin(ssid, password);
    WiFi.setSleep(false);

    Serial.print("WiFi connecting");
    while (WiFi.status() != WL_CONNECTED) {
    delay(200);
    Serial.print(".");
    }
    Serial.println("");
    Serial.println("WiFi connected");

    // 5. Start Web Server
    startCameraServer();

    Serial.print("Camera Ready! Use 'http://");
    Serial.print(WiFi.localIP());
    Serial.println("' to connect");
}

// ------------------------------------------------------------------------
// --- LOOP FUNCTION ---
// ------------------------------------------------------------------------

void loop() {
    // Continuously check for motion if connected
    if (!is_recording && WiFi.status() == WL_CONNECTED) {
        detect_and_record_motion();
        delay(10);
    } 
}

// ------------------------------------------------------------------------
// --- CORE SECURITY FUNCTIONS ---
// ------------------------------------------------------------------------

void send_uart_command(const String& command) {
    Serial2.print(command);
    Serial.print("UART Sent: ");
    Serial.print(command);
}

void handle_unlock_request(bool authorized) {
    if (authorized) {
        Serial.println("Authorized UNLOCK request received from web.");
        send_uart_command(CMD_UNLOCK); // Send UNLOCK command
    } else {
        Serial.println("Unauthorized ATTEMPT notification sent.");
        send_uart_command(CMD_ATTEMPT); // Send UNAUTHORIZED ATTEMPT command
    }
}

/**
 * @brief Simple frame difference motion detection and video saving.
 */
void detect_and_record_motion() {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return;

    // Check for frame difference motion
    if (abs((long)fb->len - (long)last_frame_size) > MOTION_THRESHOLD) {
        Serial.printf("⚠️ Motion Detected! Frame delta: %ld. Starting recording.\n", abs((long)fb->len - (long)last_frame_size));
        
        if (is_recording) {
            esp_camera_fb_return(fb);
            return; 
        }

        is_recording = true;
        last_motion_detection = millis();

        // Start clip recording
        String filename = "/clip_" + String(last_motion_detection) + "_" + String(NUM_FRAMES_TO_RECORD) + ".mjpeg";
        File clipFile = SD_MMC.open(filename.c_str(), FILE_WRITE);

        if (clipFile) {
            Serial.printf("🎬 Recording to %s... Max size: %lu bytes\n", filename.c_str(), MAX_RECORDING_SIZE);
            
            // Write the first frame that triggered the detection
            clipFile.write((const uint8_t*)fb->buf, fb->len);
            esp_camera_fb_return(fb); // Return the initial frame

            // Continue recording subsequent frames
            for (int i = 1; i < NUM_FRAMES_TO_RECORD; i++) {
                if (clipFile.size() >= MAX_RECORDING_SIZE) {
                    Serial.println("Max recording size reached.");
                    break;
                }
                
                camera_fb_t *frame = esp_camera_fb_get();
                if (!frame) {
                    delay(100); 
                    continue; 
                }
                
                if (frame->len > 0) {
                    clipFile.write((const uint8_t*)frame->buf, frame->len);
                }
                esp_camera_fb_return(frame);
                delay(100); 
            }
            
            clipFile.close();
            Serial.printf("✅ Recording finished. Clip saved: %s (Size: %lu bytes)\n", filename.c_str(), clipFile.size());
        } else {
            Serial.println("❌ Failed to open file for recording.");
            // If we failed to open the file, the initial fb was returned above, so we don't need to return it here.
        }
        
        is_recording = false;
        
        // After recording, get a fresh frame to reset last_frame_size for next comparison
        fb = esp_camera_fb_get();
        if (!fb) return;
    }

    last_frame_size = fb->len;
    esp_camera_fb_return(fb);
}

// ------------------------------------------------------------------------
// --- WEB SERVER HANDLERS ---
// ------------------------------------------------------------------------

/**
 * @brief Custom HTML content for the web portal. (Includes auth check and stream)
 */
esp_err_t index_handler(httpd_req_t *req) {
    const char* html_content = R"rawliteral(
        <html>
        <head>
            <title>ESP32-S3 Security Portal</title>
            <meta name="viewport" content="width=device-width, initial-scale=1.0">
            <script>
                // SIMPLE DEMO AUTH KEY (Replace with proper server-side authentication for security)
                const AUTH_KEY = "124789"; 
            </script>
        </head>
        <body style="font-family: sans-serif; text-align: center;">
            <h2 style="color: #333;">Live Door Cam Feed</h2>
            <img id="stream" src="/stream" style="width: 100%; max-width: 600px; border: 3px solid #007bff;"><br><br>
            
            <input type="password" id="authCode" placeholder="Enter Unlock Code" style="padding: 10px; font-size: 16px; margin-bottom: 10px;"><br>

            <button onclick="attemptUnlock()" 
                    style="padding: 15px 30px; font-size: 20px; background-color: #007bff; color: white; border: none; border-radius: 5px; cursor: pointer;">
                🔑 Attempt UNLOCK
            </button>
            
            <p><a href="/files" style="color: #007bff; text-decoration: none;">📁 View Recorded Clips (SD Card)</a></p>

            <script>
                function attemptUnlock() {
                    const code = document.getElementById('authCode').value;
                    // Determine if authorization is successful and append to URL query
                    const endpoint = (code === AUTH_KEY) ? '/unlock?auth=true' : '/unlock?auth=false';
                    
                    fetch(endpoint)
                        .then(response => response.text())
                        .then(text => {
                            if (code === AUTH_KEY) {
                                alert('🔓 Authorized. Unlock command sent.');
                            } else {
                                alert('❌ Unauthorized attempt detected. Notification sent to STM32.');
                            }
                            document.getElementById('authCode').value = ''; // Clear input
                        });
                }
            </script>
        </body>
        </html>
    )rawliteral";
    httpd_resp_send(req, html_content, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/**
 * @brief Handles the unlock request with a simple authentication check.
 */
esp_err_t unlock_handler(httpd_req_t *req) {
    char* buf;
    size_t buf_len;
    bool authorized = false;

    buf_len = httpd_req_get_url_query_len(req) + 1;
    if (buf_len > 1) {
        buf = (char*)malloc(buf_len);
        if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
            char param[10];
            if (httpd_query_key_value(buf, "auth", param, sizeof(param)) == ESP_OK) {
                if (strcmp(param, "true") == 0) {
                    authorized = true;
                }
            }
        }
        free(buf);
    }

    handle_unlock_request(authorized);
    
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

/**
 * @brief Lists files on the SD card for viewing/downloading clips.
 */
esp_err_t file_list_handler(httpd_req_t *req) {
    String output = "<html><body style='font-family: sans-serif;'><h2>Recorded Clips</h2>";
    
    File root = SD_MMC.open("/");
    File file = root.openNextFile();
    
    while(file){
        if(!file.isDirectory()){
            output += "<p><a href='/download?name=" + String(file.name()) + "'>";
            float size_kb = (float)file.size() / 1024.0;
            output += String(file.name()) + "</a> (" + String(size_kb, 1) + " KB)</p>"; 
        }
        file = root.openNextFile();
    }
    
    output += "<p><a href='/'>← Back to Live Stream</a></p></body></html>";
    httpd_resp_send(req, output.c_str(), HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/**
 * @brief Handles file download requests from the web portal.
 */
esp_err_t download_handler(httpd_req_t *req) {
    char* buf;
    size_t buf_len;
    
    buf_len = httpd_req_get_url_query_len(req) + 1;
    if (buf_len > 1) {
        buf = (char*)malloc(buf_len);
        if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
            char param[32];
            if (httpd_query_key_value(buf, "name", param, sizeof(param)) == ESP_OK) {
                String path = "/" + String(param);
                File file = SD_MMC.open(path.c_str(), FILE_READ);
                
                if (file) {
                    // Set the correct Content-Length header 
                    char content_len_hdr[32];
                    snprintf(content_len_hdr, 32, "%lu", (uint32_t)file.size());
                    httpd_resp_set_hdr(req, "Content-Length", content_len_hdr);
                    
                    httpd_resp_set_type(req, "application/octet-stream");
                    
                    String header_value = "attachment; filename=\"" + String(param) + "\"";
                    httpd_resp_set_hdr(req, "Content-Disposition", header_value.c_str());
                    
                    uint8_t *stream_buf = (uint8_t *)malloc(1024);
                    size_t read_bytes;
                    
                    if (stream_buf) {
                        do {
                            read_bytes = file.read(stream_buf, 1024);
                            if (read_bytes > 0) {
                                httpd_resp_send_chunk(req, (const char *)stream_buf, read_bytes);
                            }
                        } while (read_bytes > 0);
                        
                        free(stream_buf);
                    }
                    
                    file.close();
                    httpd_resp_send_chunk(req, NULL, 0); 
                    free(buf);
                    return ESP_OK;
                }
            }
        }
        free(buf);
    }
    httpd_resp_send_404(req);
    return ESP_FAIL;
}

// ------------------------------------------------------------------------
// --- WEB SERVER INIT ---
// ------------------------------------------------------------------------

void startCameraServer() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 16;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL };
    httpd_uri_t stream_uri = { .uri = "/stream", .method = HTTP_GET, .handler = (esp_err_t (*)(httpd_req_t *)) &camera_stream_handler, .user_ctx = NULL };
    httpd_uri_t unlock_uri = { .uri = "/unlock*", .method = HTTP_GET, .handler = unlock_handler, .user_ctx = NULL };
    httpd_uri_t file_list_uri = { .uri = "/files", .method = HTTP_GET, .handler = file_list_handler, .user_ctx = NULL };
    httpd_uri_t download_uri = { .uri = "/download*", .method = HTTP_GET, .handler = download_handler, .user_ctx = NULL };
    
    // Start the httpd server
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_register_uri_handler(server, &index_uri);
        httpd_register_uri_handler(server, &stream_uri);
        httpd_register_uri_handler(server, &unlock_uri);
        httpd_register_uri_handler(server, &file_list_uri);
        httpd_register_uri_handler(server, &download_uri);
    }
}

// ------------------------------------------------------------------------
// --- CAMERA STREAM HANDLER (USING fmt2jpg_cb) ---
// ------------------------------------------------------------------------

esp_err_t camera_stream_handler(httpd_req_t *req){
    camera_fb_t * fb = NULL;
    esp_err_t res = ESP_OK;
    char * part_buf[64];
    static int64_t last_frame = 0;
    if(!last_frame) {
        last_frame = esp_timer_get_time();
    }
    
    // Set the Multipart Boundary Header
    res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=123456789000000000000987654321");
    if(res != ESP_OK){
        return res;
    }

    while(true){
        fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Camera capture failed");
            res = ESP_FAIL;
        } else {
            size_t jpeg_len = fb->len; // Assume JPEG length initially
            
            // 1. Send the multipart header
            size_t hlen = snprintf((char *)part_buf, 64, "--123456789000000000000987654321\nContent-Type: image/jpeg\nContent-Length: %u\n\n", jpeg_len);
            
            if(httpd_resp_send_chunk(req, (const char *)part_buf, hlen) != ESP_OK){
                res = ESP_FAIL;
            } else {
                // 2. Process the Image Data
                if(fb->format == PIXFORMAT_JPEG){
                    // If already JPEG, send the buffer directly as one chunk
                    res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
                } else {
                    // Use fmt2jpg_cb to convert and stream the data in chunks
                    if(!fmt2jpg_cb(fb->buf, fb->len, fb->width, fb->height, fb->format, 80, jpg_chunking_cb, req)){
                        ESP_LOGE(TAG, "JPEG callback conversion failed");
                        res = ESP_FAIL;
                    }
                }
            }

            // 3. Send the trailing newline and return the buffer
            if(res == ESP_OK){
                res = httpd_resp_send_chunk(req, "\n", 1);
            }
            
            // Return the framebuffer to the camera system
            esp_camera_fb_return(fb); 
            fb = NULL;
        }
        
        if(res != ESP_OK){
            break;
        }
        
        // FPS calculation...
        int64_t current_frame = esp_timer_get_time();
        int64_t frame_time = current_frame - last_frame;
        last_frame = current_frame;
        int fps = 1000000LL / frame_time;
        // NOTE: fb->len is not reliable here for converted frames, use 0 for simplicity.
        ESP_LOGI(TAG, "MJPG: %uB %ldms (%dfps)", (uint32_t)(fb ? fb->len : 0), (int32_t)(frame_time / 1000), fps);
    }

    last_frame = 0;
    return res;
}

void setupLedFlash() {
    // LED_GPIO_NUM is defined in camera_pins.h.
    pinMode(LED_GPIO_NUM, OUTPUT);
    digitalWrite(LED_GPIO_NUM, LOW); // Turn it off initially
}