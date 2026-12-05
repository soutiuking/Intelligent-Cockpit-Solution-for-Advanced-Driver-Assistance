#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// AI Thinker ESP32-CAM + OV2640
// 推荐入口：ESP32-CAM 自建热点 192.168.8.1，并嵌入 192.168.8.250 的控制台。
// 兼容入口：同时连接 ESP8266 热点，并固定使用 192.168.4.250。

const char *PRIMARY_SSID = "ESP8266-SMART-DRIVE";
const char *PRIMARY_PASS = "12345678";
const char *CAMERA_AP_SSID = "ESP32-CAM-VIDEO";
const char *CAMERA_AP_PASS = "12345678";
const uint8_t WIFI_CHANNEL = 6;
const uint32_t WIFI_RETRY_MS = 30000;

const IPAddress CAMERA_IP(192, 168, 4, 250);
const IPAddress CAMERA_GATEWAY(192, 168, 4, 1);
const IPAddress CAMERA_SUBNET(255, 255, 255, 0);
const IPAddress CAMERA_AP_IP(192, 168, 8, 1);
const IPAddress CAMERA_AP_GATEWAY(192, 168, 8, 1);
const IPAddress CAMERA_AP_SUBNET(255, 255, 255, 0);

// AI Thinker ESP32-CAM 引脚
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_LED_GPIO_NUM 4

static httpd_handle_t pageServer = nullptr;
static httpd_handle_t streamServer = nullptr;
static uint32_t lastReconnectAt = 0;
static SemaphoreHandle_t cameraMutex = nullptr;
static bool cameraHasPsram = false;
static volatile bool cameraRestartPending = false;
static volatile uint32_t cameraRestartRequestedAt = 0;

enum CameraProfileIndex : uint8_t {
  PROFILE_SMOOTH = 0,
  PROFILE_BALANCED,
  PROFILE_CLEAR,
  PROFILE_COUNT
};

// 必须放在首个函数定义之前。Arduino 会自动为 .ino 函数生成声明，
// 若枚举留在 applyCameraProfile() 前才定义，自动声明会先引用一个未知类型。
enum ProfileApplyResult : uint8_t {
  PROFILE_APPLY_OK = 0,
  PROFILE_APPLY_UNAVAILABLE,
  PROFILE_APPLY_BUSY,
  PROFILE_APPLY_CAMERA_ERROR,
  PROFILE_APPLY_ROLLBACK_FAILED
};

struct CameraProfile {
  const char *id;
  const char *frameSizeName;
  framesize_t frameSize;
  uint16_t width;
  uint16_t height;
  uint8_t jpegQuality;
};

static const CameraProfile CAMERA_PROFILES[PROFILE_COUNT] = {
    {"smooth", "QVGA", FRAMESIZE_QVGA, 320, 240, 18},
    {"balanced", "CIF", FRAMESIZE_CIF, 400, 296, 16},
    {"clear", "VGA", FRAMESIZE_VGA, 640, 480, 12},
};

// 只有在传感器的两项设置都成功后才更新，HTTP 状态不会暴露半切换状态。
static volatile uint8_t activeProfileIndex = PROFILE_BALANCED;

#define STREAM_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY;
static const char *STREAM_DELIMITER = "\r\n--" STREAM_BOUNDARY "\r\n";
static const char *STREAM_HEADER = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static const char ROOT_PAGE[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>ESP32-CAM 视频端</title><style>
body{margin:0;background:#07111e;color:#eef6ff;font-family:Arial,"Microsoft YaHei",sans-serif}.wrap{max-width:980px;margin:auto;padding:16px}.card{background:#101d2d;border:1px solid #29405a;border-radius:16px;padding:14px;margin:12px 0}h2,h3{margin:5px 0 12px}img{display:block;width:100%;aspect-ratio:4/3;object-fit:contain;background:#02060a;border-radius:12px}.small{color:#9bb0c5;line-height:1.7}.ok{color:#35d59a}.wait{color:#ffcb66}a{color:#55bdff}iframe{display:block;width:100%;height:1300px;border:0;border-radius:12px;background:#07111e}@media(max-width:700px){.wrap{padding:8px}.card{padding:8px}iframe{height:1500px}}
</style></head><body><div class="wrap"><h2>智能驾驶 · ESP32-CAM 总控页</h2><div class="card"><img id="v" alt="摄像头画面"><p class="small"><span id="net" class="wait">正在建立双板连接</span>　·　<a href="/capture">拍摄单张照片</a>　·　<a href="/status">状态 JSON</a></p></div><div class="card"><h3>ESP8266 驾驶控制台</h3><p class="small">下方控制台来自 ESP8266；摄像头画面不会重复加载。</p><iframe id="control" title="ESP8266 驾驶控制台"></iframe></div></div><script>
const video=document.getElementById('v'),net=document.getElementById('net'),control=document.getElementById('control'),viaCameraAp=location.hostname.startsWith('192.168.8.');video.src='http://'+location.hostname+':81/stream?t='+Date.now();async function check(){try{let x=await fetch('/status',{cache:'no-store'}).then(r=>r.json()),ready=viaCameraAp?x.apClients>=2:x.staConnected;net.textContent=ready?'ESP8266 控制端已连接':'等待 ESP8266 控制端接入';net.className=ready?'ok':'wait';if(ready&&!control.src)control.src=viaCameraAp?'http://192.168.8.250/':'http://192.168.4.1/'}catch(e){net.textContent='网络状态读取失败';net.className='wait'}}setInterval(check,2000);check()
</script></body></html>
)HTML";

static esp_err_t rootHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, ROOT_PAGE, HTTPD_RESP_USE_STRLEN);
}

static void setJsonHeaders(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
}

static CameraProfileIndex currentProfileIndex() {
  const uint8_t index = activeProfileIndex;
  return index < PROFILE_COUNT ? static_cast<CameraProfileIndex>(index) : PROFILE_SMOOTH;
}

static bool profileIsAvailable(CameraProfileIndex index) {
  // 无 PSRAM 时启动缓冲区只按 QVGA 分配，禁止运行时升到更大分辨率。
  return cameraHasPsram || index == PROFILE_SMOOTH;
}

static int findProfileIndex(const char *id) {
  for (uint8_t i = 0; i < PROFILE_COUNT; ++i) {
    if (strcmp(id, CAMERA_PROFILES[i].id) == 0) return i;
  }
  return -1;
}

static esp_err_t sendJsonError(httpd_req_t *req, const char *status, const char *error,
                               const char *message) {
  char json[192];
  snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\",\"message\":\"%s\"}", error,
           message);
  httpd_resp_set_status(req, status);
  setJsonHeaders(req);
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t sendProfileState(httpd_req_t *req) {
  const CameraProfileIndex index = currentProfileIndex();
  const CameraProfile &profile = CAMERA_PROFILES[index];
  char json[640];
  snprintf(
      json, sizeof(json),
      "{\"ok\":true,\"profile\":\"%s\",\"frameSize\":\"%s\",\"frameWidth\":%u,"
      "\"frameHeight\":%u,\"jpegQuality\":%u,\"psram\":%s,\"profiles\":["
      "{\"id\":\"smooth\",\"frameSize\":\"QVGA\",\"frameWidth\":320,\"frameHeight\":240,"
      "\"jpegQuality\":18,\"available\":true},"
      "{\"id\":\"balanced\",\"frameSize\":\"CIF\",\"frameWidth\":400,\"frameHeight\":296,"
      "\"jpegQuality\":16,\"available\":%s},"
      "{\"id\":\"clear\",\"frameSize\":\"VGA\",\"frameWidth\":640,\"frameHeight\":480,"
      "\"jpegQuality\":12,\"available\":%s}]}",
      profile.id, profile.frameSizeName, static_cast<unsigned>(profile.width),
      static_cast<unsigned>(profile.height), static_cast<unsigned>(profile.jpegQuality),
      cameraHasPsram ? "true" : "false", cameraHasPsram ? "true" : "false",
      cameraHasPsram ? "true" : "false");
  setJsonHeaders(req);
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static ProfileApplyResult applyCameraProfile(CameraProfileIndex requestedIndex) {
  if (static_cast<uint8_t>(requestedIndex) >= PROFILE_COUNT) {
    return PROFILE_APPLY_CAMERA_ERROR;
  }
  if (!profileIsAvailable(requestedIndex)) return PROFILE_APPLY_UNAVAILABLE;
  if (!cameraMutex || xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
    return PROFILE_APPLY_BUSY;
  }

  const CameraProfileIndex previousIndex = currentProfileIndex();
  if (requestedIndex == previousIndex) {
    xSemaphoreGive(cameraMutex);
    return PROFILE_APPLY_OK;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) {
    xSemaphoreGive(cameraMutex);
    return PROFILE_APPLY_CAMERA_ERROR;
  }

  const CameraProfile &requested = CAMERA_PROFILES[requestedIndex];
  const CameraProfile &previous = CAMERA_PROFILES[previousIndex];
  const int frameResult = sensor->set_framesize(sensor, requested.frameSize);
  const int qualityResult = frameResult == 0 ? sensor->set_quality(sensor, requested.jpegQuality) : -1;
  if (frameResult != 0 || qualityResult != 0) {
    // 若任一寄存设置失败，恢复原档位；回滚也失败时延迟重启，避免继续报告错误状态。
    const int rollbackFrameResult = sensor->set_framesize(sensor, previous.frameSize);
    const int rollbackQualityResult = sensor->set_quality(sensor, previous.jpegQuality);
    if (rollbackFrameResult != 0 || rollbackQualityResult != 0) {
      Serial.printf("Camera profile rollback failed: frame=%d, quality=%d; restarting.\n",
                    rollbackFrameResult, rollbackQualityResult);
      cameraRestartRequestedAt = millis();
      cameraRestartPending = true;
      xSemaphoreGive(cameraMutex);
      return PROFILE_APPLY_ROLLBACK_FAILED;
    }
    xSemaphoreGive(cameraMutex);
    return PROFILE_APPLY_CAMERA_ERROR;
  }

  activeProfileIndex = requestedIndex;
  xSemaphoreGive(cameraMutex);
  Serial.printf("Camera profile changed: %s (%ux%u, JPEG quality %u)\n", requested.id,
                static_cast<unsigned>(requested.width), static_cast<unsigned>(requested.height),
                static_cast<unsigned>(requested.jpegQuality));
  return PROFILE_APPLY_OK;
}

static esp_err_t profileGetHandler(httpd_req_t *req) {
  return sendProfileState(req);
}

static esp_err_t profilePostHandler(httpd_req_t *req) {
  const size_t queryLength = httpd_req_get_url_query_len(req);
  if (queryLength == 0) {
    return sendJsonError(req, "400 Bad Request", "missing_mode",
                         "Use mode=smooth, balanced, or clear");
  }

  char query[64];
  char mode[16];
  if (queryLength >= sizeof(query) ||
      httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "mode", mode, sizeof(mode)) != ESP_OK) {
    return sendJsonError(req, "400 Bad Request", "invalid_query",
                         "Use mode=smooth, balanced, or clear");
  }

  const int requested = findProfileIndex(mode);
  if (requested < 0) {
    return sendJsonError(req, "400 Bad Request", "invalid_mode",
                         "Use mode=smooth, balanced, or clear");
  }

  switch (applyCameraProfile(static_cast<CameraProfileIndex>(requested))) {
    case PROFILE_APPLY_OK:
      return sendProfileState(req);
    case PROFILE_APPLY_UNAVAILABLE:
      return sendJsonError(req, "409 Conflict", "psram_required",
                           "Balanced and clear profiles require PSRAM");
    case PROFILE_APPLY_BUSY:
      return sendJsonError(req, "503 Service Unavailable", "camera_busy",
                           "Camera is busy; retry shortly");
    case PROFILE_APPLY_ROLLBACK_FAILED:
      return sendJsonError(req, "500 Internal Server Error", "rollback_failed",
                           "Camera state is inconsistent; device will restart");
    default:
      return sendJsonError(req, "500 Internal Server Error", "camera_error",
                           "Camera rejected the requested profile");
  }
}

static esp_err_t profileOptionsHandler(httpd_req_t *req) {
  httpd_resp_set_status(req, "204 No Content");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
  return httpd_resp_send(req, nullptr, 0);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[384];
  const bool connected = WiFi.status() == WL_CONNECTED;
  const IPAddress staIp = WiFi.localIP();
  const IPAddress apIp = WiFi.softAPIP();
  const CameraProfile &profile = CAMERA_PROFILES[currentProfileIndex()];
  snprintf(json, sizeof(json),
           "{\"camera\":true,\"staConnected\":%s,\"apClients\":%u,\"staIp\":\"%u.%u.%u.%u\","
           "\"apIp\":\"%u.%u.%u.%u\",\"rssi\":%d,\"profile\":\"%s\",\"frameSize\":\"%s\","
           "\"frameWidth\":%u,\"frameHeight\":%u,\"jpegQuality\":%u,\"psram\":%s}",
           connected ? "true" : "false", static_cast<unsigned>(WiFi.softAPgetStationNum()),
           static_cast<unsigned>(staIp[0]), static_cast<unsigned>(staIp[1]),
           static_cast<unsigned>(staIp[2]), static_cast<unsigned>(staIp[3]),
           static_cast<unsigned>(apIp[0]), static_cast<unsigned>(apIp[1]),
           static_cast<unsigned>(apIp[2]), static_cast<unsigned>(apIp[3]),
           connected ? WiFi.RSSI() : 0, profile.id, profile.frameSizeName,
           static_cast<unsigned>(profile.width), static_cast<unsigned>(profile.height),
           static_cast<unsigned>(profile.jpegQuality), cameraHasPsram ? "true" : "false");
  setJsonHeaders(req);
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t captureHandler(httpd_req_t *req) {
  if (!cameraMutex || xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_send(req, "Camera busy", HTTPD_RESP_USE_STRLEN);
  }
  camera_fb_t *fb = esp_camera_fb_get();
  xSemaphoreGive(cameraMutex);
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  const esp_err_t result = httpd_resp_send(req, reinterpret_cast<const char *>(fb->buf), fb->len);
  esp_camera_fb_return(fb);
  return result;
}

static esp_err_t streamHandler(httpd_req_t *req) {
  esp_err_t result = httpd_resp_set_type(req, STREAM_TYPE);
  if (result != ESP_OK) return result;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");

  char header[96];
  while (true) {
    if (!cameraMutex || xSemaphoreTake(cameraMutex, portMAX_DELAY) != pdTRUE) {
      result = ESP_FAIL;
      break;
    }
    camera_fb_t *fb = esp_camera_fb_get();
    xSemaphoreGive(cameraMutex);
    if (!fb) {
      result = ESP_FAIL;
      break;
    }

    result = httpd_resp_send_chunk(req, STREAM_DELIMITER, strlen(STREAM_DELIMITER));
    if (result == ESP_OK) {
      const size_t headerLength = snprintf(header, sizeof(header), STREAM_HEADER, fb->len);
      result = httpd_resp_send_chunk(req, header, headerLength);
    }
    if (result == ESP_OK) {
      result = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(fb->buf), fb->len);
    }
    esp_camera_fb_return(fb);
    if (result != ESP_OK) break;
    vTaskDelay(1);
  }
  return result;
}

static bool initCamera() {
  cameraHasPsram = psramFound();
  cameraMutex = xSemaphoreCreateMutex();
  if (!cameraMutex) {
    Serial.println("Camera mutex allocation failed.");
    return false;
  }

  camera_config_t config = {};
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
  config.pixel_format = PIXFORMAT_JPEG;

  if (cameraHasPsram) {
    // 先按最大可选档 VGA 分配帧缓冲，再在初始化后降到默认 CIF。
    // 这样运行时切回 VGA 不会超出启动时分配的缓冲区。
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 18;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  const esp_err_t error = esp_camera_init(&config);
  if (error != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", error);
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) {
    Serial.println("Camera sensor unavailable after initialization.");
    esp_camera_deinit();
    return false;
  }

  const CameraProfileIndex initialIndex = cameraHasPsram ? PROFILE_BALANCED : PROFILE_SMOOTH;
  const CameraProfile &initial = CAMERA_PROFILES[initialIndex];
  if (sensor->set_framesize(sensor, initial.frameSize) != 0 ||
      sensor->set_quality(sensor, initial.jpegQuality) != 0) {
    Serial.println("Camera default profile setup failed.");
    esp_camera_deinit();
    return false;
  }
  activeProfileIndex = initialIndex;
  sensor->set_vflip(sensor, 0);    // 若画面倒置，改为 1
  sensor->set_hmirror(sensor, 0);  // 若需要镜像，改为 1
  return true;
}

static void startServers() {
  httpd_config_t pageConfig = HTTPD_DEFAULT_CONFIG();
  pageConfig.server_port = 80;
  pageConfig.max_uri_handlers = 6;
  pageConfig.lru_purge_enable = true;
  if (httpd_start(&pageServer, &pageConfig) == ESP_OK) {
    const httpd_uri_t rootUri = {"/", HTTP_GET, rootHandler, nullptr};
    const httpd_uri_t statusUri = {"/status", HTTP_GET, statusHandler, nullptr};
    const httpd_uri_t captureUri = {"/capture", HTTP_GET, captureHandler, nullptr};
    const httpd_uri_t profileGetUri = {"/camera/profile", HTTP_GET, profileGetHandler, nullptr};
    const httpd_uri_t profilePostUri = {"/camera/profile", HTTP_POST, profilePostHandler, nullptr};
    const httpd_uri_t profileOptionsUri = {"/camera/profile", HTTP_OPTIONS, profileOptionsHandler, nullptr};
    httpd_register_uri_handler(pageServer, &rootUri);
    httpd_register_uri_handler(pageServer, &statusUri);
    httpd_register_uri_handler(pageServer, &captureUri);
    httpd_register_uri_handler(pageServer, &profileGetUri);
    httpd_register_uri_handler(pageServer, &profilePostUri);
    httpd_register_uri_handler(pageServer, &profileOptionsUri);
  }

  httpd_config_t streamConfig = HTTPD_DEFAULT_CONFIG();
  streamConfig.server_port = 81;
  streamConfig.ctrl_port = pageConfig.ctrl_port + 1;
  streamConfig.lru_purge_enable = true;
  if (httpd_start(&streamServer, &streamConfig) == ESP_OK) {
    const httpd_uri_t streamUri = {"/stream", HTTP_GET, streamHandler, nullptr};
    httpd_register_uri_handler(streamServer, &streamUri);
  }
}

static void configureNetwork() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(CAMERA_AP_IP, CAMERA_AP_GATEWAY, CAMERA_AP_SUBNET);
  WiFi.softAP(CAMERA_AP_SSID, CAMERA_AP_PASS, WIFI_CHANNEL, false, 8);
  WiFi.config(CAMERA_IP, CAMERA_GATEWAY, CAMERA_SUBNET);
  WiFi.begin(PRIMARY_SSID, PRIMARY_PASS, WIFI_CHANNEL);
  lastReconnectAt = millis();
  Serial.printf("Camera AP: %s, total page: http://192.168.8.1/\n", CAMERA_AP_SSID);
  Serial.printf("Connecting to ESP8266 AP: %s\n", PRIMARY_SSID);
}

void setup() {
  Serial.begin(115200);
  pinMode(FLASH_LED_GPIO_NUM, OUTPUT);
  digitalWrite(FLASH_LED_GPIO_NUM, LOW);

  if (!initCamera()) {
    Serial.println("Camera unavailable; restarting in 5 seconds.");
    delay(5000);
    ESP.restart();
  }

  WiFi.persistent(false);
  WiFi.setSleep(false);
  configureNetwork();
  startServers();
  Serial.println("MJPEG stream port: 81, path: /stream");
  Serial.println("Camera profile API: GET/POST /camera/profile");
}

void loop() {
  const uint32_t now = millis();
  if (cameraRestartPending && now - cameraRestartRequestedAt >= 1500) {
    Serial.println("Restarting after camera profile rollback failure.");
    ESP.restart();
  }
  if (WiFi.status() == WL_CONNECTED) {
    static bool announced = false;
    if (!announced) {
      Serial.printf("ESP8266 AP connected. Alternate camera page: http://%s/\n", WiFi.localIP().toString().c_str());
      announced = true;
    }
  } else {
    if (now - lastReconnectAt >= WIFI_RETRY_MS) {
      WiFi.reconnect();
      lastReconnectAt = now;
    }
  }
  delay(20);
}
