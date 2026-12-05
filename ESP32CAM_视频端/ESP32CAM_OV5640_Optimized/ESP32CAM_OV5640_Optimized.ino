#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/*
 * AI Thinker ESP32-CAM + OV5640 实时视频优化版
 *
 * 优化目标：
 * 1. 默认 VGA，兼顾清晰度和帧率；JPEG 由摄像头输出，减少 ESP32 运算量。
 * 2. 有 PSRAM 时使用双帧缓冲和 CAMERA_GRAB_LATEST，优先发送最新画面。
 * 3. 关闭 Wi-Fi 休眠，降低 MJPEG 卡顿和延迟。
 * 4. 针对 OV5640 打开镜头校正、坏点修复、降噪和适度锐化。
 * 5. 保留原工程的双网络入口、控制台内嵌方式和 /stream 地址。
 *
 * 注意：Arduino IDE 中请选择启用 PSRAM 的分区/板卡配置；没有 PSRAM 时只开放 CIF。
 */

// --------------------------- 网络参数 ---------------------------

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

// ---------------------- AI Thinker 摄像头引脚 ----------------------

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

// --------------------------- 视频档位 ---------------------------

enum : uint8_t {
  PROFILE_FAST = 0,
  PROFILE_BALANCED,
  PROFILE_CLEAR,
  PROFILE_COUNT
};

enum : uint8_t {
  APPLY_OK = 0,
  APPLY_UNAVAILABLE,
  APPLY_BUSY,
  APPLY_CAMERA_ERROR,
  APPLY_ROLLBACK_FAILED
};

struct CameraProfile {
  const char *id;
  const char *label;
  const char *frameSizeName;
  framesize_t frameSize;
  uint16_t width;
  uint16_t height;
  uint8_t jpegQuality;
};

// JPEG quality 数值越小画质越好、数据量越大。
// balanced 使用较高分辨率配合适度压缩，是默认实时视频档。
static const CameraProfile CAMERA_PROFILES[PROFILE_COUNT] = {
    {"fast", "流畅", "CIF", FRAMESIZE_CIF, 400, 296, 22},
    {"balanced", "均衡", "VGA", FRAMESIZE_VGA, 640, 480, 18},
    {"clear", "清晰", "SVGA", FRAMESIZE_SVGA, 800, 600, 14},
};

static volatile uint8_t activeProfileIndex = PROFILE_BALANCED;
static bool cameraHasPsram = false;
static uint16_t detectedSensorPid = 0;

// --------------------------- 运行状态 ---------------------------

static httpd_handle_t pageServer = nullptr;
static httpd_handle_t streamServer = nullptr;
static SemaphoreHandle_t cameraMutex = nullptr;
static SemaphoreHandle_t streamClientMutex = nullptr;
static uint32_t lastReconnectAt = 0;
static volatile bool cameraRestartPending = false;
static volatile uint32_t cameraRestartRequestedAt = 0;
static volatile bool streamOnline = false;
static volatile uint32_t measuredFpsX10 = 0;
static volatile uint32_t measuredAverageJpegBytes = 0;
static volatile uint32_t lastFrameAt = 0;

#define STREAM_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY;
static const char *STREAM_DELIMITER = "\r\n--" STREAM_BOUNDARY "\r\n";
static const char *STREAM_HEADER = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// --------------------------- 网页界面 ---------------------------

static const char ROOT_PAGE[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>OV5640 视频端</title><style>
body{margin:0;background:#07111e;color:#eef6ff;font-family:Arial,"Microsoft YaHei",sans-serif}.wrap{max-width:980px;margin:auto;padding:16px}.card{background:#101d2d;border:1px solid #29405a;border-radius:16px;padding:14px;margin:12px 0}h2,h3{margin:5px 0 12px}img{display:block;width:100%;aspect-ratio:4/3;object-fit:contain;background:#02060a;border-radius:12px}.small{color:#9bb0c5;line-height:1.7}.ok{color:#35d59a}.wait{color:#ffcb66}a{color:#55bdff}.profiles{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0}.profiles button{border:1px solid #386083;border-radius:10px;padding:9px 15px;background:#172c42;color:#eaf5ff;cursor:pointer}.profiles button.active{background:#1579b8;border-color:#55bdff}.stats{display:grid;grid-template-columns:repeat(4,minmax(90px,1fr));gap:8px}.stat{background:#091522;border-radius:10px;padding:9px}.stat b{display:block;font-size:18px;margin-top:4px}iframe{display:block;width:100%;height:1300px;border:0;border-radius:12px;background:#07111e}@media(max-width:700px){.wrap{padding:8px}.card{padding:8px}.stats{grid-template-columns:repeat(2,1fr)}iframe{height:1500px}}
</style></head><body><div class="wrap"><h2>智能驾驶 · OV5640 视频端</h2><div class="card"><img id="v" alt="摄像头画面"><div class="profiles"><button data-mode="fast">流畅 CIF</button><button data-mode="balanced">均衡 VGA</button><button data-mode="clear">清晰 SVGA</button></div><div class="stats"><div class="stat">实时帧率<b id="fps">--</b></div><div class="stat">平均帧大小<b id="kb">--</b></div><div class="stat">Wi-Fi 信号<b id="rssi">--</b></div><div class="stat">当前档位<b id="profile">--</b></div></div><p class="small"><span id="net" class="wait">正在建立双板连接</span>　·　<a href="/capture">拍摄单张照片</a>　·　<a href="/status">状态 JSON</a></p></div><div class="card"><h3>ESP8266 驾驶控制台</h3><p class="small">视频由 ESP32-CAM 直接发送；下方只加载驾驶控制页面。</p><iframe id="control" title="ESP8266 驾驶控制台"></iframe></div></div><script>
const video=document.getElementById('v'),net=document.getElementById('net'),control=document.getElementById('control'),viaCameraAp=location.hostname.startsWith('192.168.8.');
video.src='http://'+location.hostname+':81/stream?t='+Date.now();
async function check(){try{const x=await fetch('/status',{cache:'no-store'}).then(r=>r.json()),ready=viaCameraAp?x.apClients>=2:x.staConnected;net.textContent=ready?'ESP8266 控制端已连接':'等待 ESP8266 控制端接入';net.className=ready?'ok':'wait';document.getElementById('fps').textContent=x.fps.toFixed(1)+' FPS';document.getElementById('kb').textContent=x.averageJpegKB.toFixed(1)+' KB';document.getElementById('rssi').textContent=x.staConnected?x.rssi+' dBm':'未连接';document.getElementById('profile').textContent=x.profileLabel;document.querySelectorAll('[data-mode]').forEach(b=>b.classList.toggle('active',b.dataset.mode===x.profile));if(ready&&!control.src)control.src=viaCameraAp?'http://192.168.8.250/':'http://192.168.4.1/'}catch(e){net.textContent='状态读取失败';net.className='wait'}}
document.querySelectorAll('[data-mode]').forEach(b=>b.onclick=async()=>{b.disabled=true;try{const r=await fetch('/camera/profile?mode='+b.dataset.mode,{method:'POST'}),x=await r.json();if(!r.ok)alert(x.message||'档位切换失败');await check()}catch(e){alert('档位切换失败')}finally{b.disabled=false}});setInterval(check,1500);check();
</script></body></html>
)HTML";

// 只在函数签名中使用 Arduino 预处理器已知的基础类型，避免 .ino 自动声明
// 在自定义 enum 定义之前生成而导致 “does not name a type”。

static void setJsonHeaders(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
}

static uint8_t currentProfileIndex() {
  const uint8_t index = activeProfileIndex;
  return index < PROFILE_COUNT ? index : static_cast<uint8_t>(PROFILE_FAST);
}

static bool profileIsAvailable(uint8_t index) {
  return index < PROFILE_COUNT && (cameraHasPsram || index == PROFILE_FAST);
}

static int findProfileIndex(const char *id) {
  for (uint8_t i = 0; i < PROFILE_COUNT; ++i) {
    if (strcmp(id, CAMERA_PROFILES[i].id) == 0) return i;
  }
  return -1;
}

static esp_err_t sendJsonError(httpd_req_t *req, const char *status, const char *error,
                               const char *message) {
  char json[224];
  snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\",\"message\":\"%s\"}",
           error, message);
  httpd_resp_set_status(req, status);
  setJsonHeaders(req);
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t rootHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, ROOT_PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t sendProfileState(httpd_req_t *req) {
  const uint8_t index = currentProfileIndex();
  const CameraProfile &profile = CAMERA_PROFILES[index];
  char json[768];
  snprintf(
      json, sizeof(json),
      "{\"ok\":true,\"profile\":\"%s\",\"profileLabel\":\"%s\",\"frameSize\":\"%s\"," 
      "\"frameWidth\":%u,\"frameHeight\":%u,\"jpegQuality\":%u,\"psram\":%s,"
      "\"profiles\":["
      "{\"id\":\"fast\",\"label\":\"流畅\",\"frameSize\":\"CIF\",\"frameWidth\":400,"
      "\"frameHeight\":296,\"jpegQuality\":22,\"available\":true},"
      "{\"id\":\"balanced\",\"label\":\"均衡\",\"frameSize\":\"VGA\",\"frameWidth\":640,"
      "\"frameHeight\":480,\"jpegQuality\":18,\"available\":%s},"
      "{\"id\":\"clear\",\"label\":\"清晰\",\"frameSize\":\"SVGA\",\"frameWidth\":800,"
      "\"frameHeight\":600,\"jpegQuality\":14,\"available\":%s}]}",
      profile.id, profile.label, profile.frameSizeName, static_cast<unsigned>(profile.width),
      static_cast<unsigned>(profile.height), static_cast<unsigned>(profile.jpegQuality),
      cameraHasPsram ? "true" : "false", cameraHasPsram ? "true" : "false",
      cameraHasPsram ? "true" : "false");
  setJsonHeaders(req);
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static uint8_t applyCameraProfile(uint8_t requestedIndex) {
  if (requestedIndex >= PROFILE_COUNT) return APPLY_CAMERA_ERROR;
  if (!profileIsAvailable(requestedIndex)) return APPLY_UNAVAILABLE;
  if (!cameraMutex || xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
    return APPLY_BUSY;
  }

  const uint8_t previousIndex = currentProfileIndex();
  if (requestedIndex == previousIndex) {
    xSemaphoreGive(cameraMutex);
    return APPLY_OK;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) {
    xSemaphoreGive(cameraMutex);
    return APPLY_CAMERA_ERROR;
  }

  const CameraProfile &requested = CAMERA_PROFILES[requestedIndex];
  const CameraProfile &previous = CAMERA_PROFILES[previousIndex];
  const int frameResult = sensor->set_framesize(sensor, requested.frameSize);
  const int qualityResult = frameResult == 0 ? sensor->set_quality(sensor, requested.jpegQuality) : -1;
  if (frameResult != 0 || qualityResult != 0) {
    const int rollbackFrame = sensor->set_framesize(sensor, previous.frameSize);
    const int rollbackQuality = sensor->set_quality(sensor, previous.jpegQuality);
    if (rollbackFrame != 0 || rollbackQuality != 0) {
      Serial.printf("Camera rollback failed: frame=%d, quality=%d\n", rollbackFrame,
                    rollbackQuality);
      cameraRestartRequestedAt = millis();
      cameraRestartPending = true;
      xSemaphoreGive(cameraMutex);
      return APPLY_ROLLBACK_FAILED;
    }
    xSemaphoreGive(cameraMutex);
    return APPLY_CAMERA_ERROR;
  }

  activeProfileIndex = requestedIndex;
  xSemaphoreGive(cameraMutex);
  Serial.printf("Profile: %s, %ux%u, JPEG quality=%u\n", requested.id,
                static_cast<unsigned>(requested.width), static_cast<unsigned>(requested.height),
                static_cast<unsigned>(requested.jpegQuality));
  return APPLY_OK;
}

static esp_err_t profileGetHandler(httpd_req_t *req) {
  return sendProfileState(req);
}

static esp_err_t profilePostHandler(httpd_req_t *req) {
  const size_t queryLength = httpd_req_get_url_query_len(req);
  if (queryLength == 0) {
    return sendJsonError(req, "400 Bad Request", "missing_mode",
                         "Use mode=fast, balanced, or clear");
  }

  char query[64];
  char mode[16];
  if (queryLength >= sizeof(query) ||
      httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "mode", mode, sizeof(mode)) != ESP_OK) {
    return sendJsonError(req, "400 Bad Request", "invalid_query",
                         "Use mode=fast, balanced, or clear");
  }

  const int requested = findProfileIndex(mode);
  if (requested < 0) {
    return sendJsonError(req, "400 Bad Request", "invalid_mode",
                         "Use mode=fast, balanced, or clear");
  }

  switch (applyCameraProfile(static_cast<uint8_t>(requested))) {
    case APPLY_OK:
      return sendProfileState(req);
    case APPLY_UNAVAILABLE:
      return sendJsonError(req, "409 Conflict", "psram_required",
                           "Balanced and clear profiles require PSRAM");
    case APPLY_BUSY:
      return sendJsonError(req, "503 Service Unavailable", "camera_busy",
                           "Camera is busy; retry shortly");
    case APPLY_ROLLBACK_FAILED:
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
  char json[640];
  const bool connected = WiFi.status() == WL_CONNECTED;
  const IPAddress staIp = WiFi.localIP();
  const IPAddress apIp = WiFi.softAPIP();
  const CameraProfile &profile = CAMERA_PROFILES[currentProfileIndex()];
  const uint32_t fpsX10 = measuredFpsX10;
  const uint32_t averageBytes = measuredAverageJpegBytes;
  const bool recentlyStreaming = streamOnline && (millis() - lastFrameAt < 3000);
  snprintf(
      json, sizeof(json),
      "{\"camera\":true,\"ov5640\":%s,\"sensorPid\":\"0x%04X\",\"staConnected\":%s,"
      "\"apClients\":%u,\"staIp\":\"%u.%u.%u.%u\",\"apIp\":\"%u.%u.%u.%u\","
      "\"rssi\":%d,\"profile\":\"%s\",\"profileLabel\":\"%s\",\"frameSize\":\"%s\","
      "\"frameWidth\":%u,\"frameHeight\":%u,\"jpegQuality\":%u,\"psram\":%s,"
      "\"streamOnline\":%s,\"fps\":%u.%u,\"averageJpegKB\":%u.%u,"
      "\"freeHeap\":%u,\"freePsram\":%u}",
      detectedSensorPid == 0x5640 ? "true" : "false", detectedSensorPid,
      connected ? "true" : "false", static_cast<unsigned>(WiFi.softAPgetStationNum()),
      static_cast<unsigned>(staIp[0]), static_cast<unsigned>(staIp[1]),
      static_cast<unsigned>(staIp[2]), static_cast<unsigned>(staIp[3]),
      static_cast<unsigned>(apIp[0]), static_cast<unsigned>(apIp[1]),
      static_cast<unsigned>(apIp[2]), static_cast<unsigned>(apIp[3]),
      connected ? WiFi.RSSI() : 0, profile.id, profile.label, profile.frameSizeName,
      static_cast<unsigned>(profile.width), static_cast<unsigned>(profile.height),
      static_cast<unsigned>(profile.jpegQuality), cameraHasPsram ? "true" : "false",
      recentlyStreaming ? "true" : "false", static_cast<unsigned>(fpsX10 / 10),
      static_cast<unsigned>(fpsX10 % 10), static_cast<unsigned>(averageBytes / 1024),
      static_cast<unsigned>((averageBytes % 1024) * 10 / 1024),
      static_cast<unsigned>(ESP.getFreeHeap()), static_cast<unsigned>(ESP.getFreePsram()));
  setJsonHeaders(req);
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t captureHandler(httpd_req_t *req) {
  if (!cameraMutex || xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_send(req, "Camera busy", HTTPD_RESP_USE_STRLEN);
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    xSemaphoreGive(cameraMutex);
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=ov5640.jpg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  const esp_err_t result =
      httpd_resp_send(req, reinterpret_cast<const char *>(fb->buf), fb->len);
  esp_camera_fb_return(fb);
  xSemaphoreGive(cameraMutex);
  return result;
}

static void recordFrameMetrics(size_t jpegBytes) {
  static uint32_t windowStartedAt = 0;
  static uint32_t windowFrames = 0;
  static uint64_t windowBytes = 0;
  const uint32_t now = millis();
  if (windowStartedAt == 0) windowStartedAt = now;
  ++windowFrames;
  windowBytes += jpegBytes;
  lastFrameAt = now;

  const uint32_t elapsed = now - windowStartedAt;
  if (elapsed >= 1000) {
    measuredFpsX10 = (windowFrames * 10000UL + elapsed / 2) / elapsed;
    measuredAverageJpegBytes =
        windowFrames ? static_cast<uint32_t>(windowBytes / windowFrames) : 0;
    windowStartedAt = now;
    windowFrames = 0;
    windowBytes = 0;
  }
}

static esp_err_t streamHandler(httpd_req_t *req) {
  if (!streamClientMutex || xSemaphoreTake(streamClientMutex, 0) != pdTRUE) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_send(req, "Only one video stream is supported", HTTPD_RESP_USE_STRLEN);
  }

  esp_err_t result = httpd_resp_set_type(req, STREAM_TYPE);
  if (result != ESP_OK) {
    xSemaphoreGive(streamClientMutex);
    return result;
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
  httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
  streamOnline = true;

  char header[96];
  while (true) {
    if (!cameraMutex || xSemaphoreTake(cameraMutex, portMAX_DELAY) != pdTRUE) {
      result = ESP_FAIL;
      break;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      xSemaphoreGive(cameraMutex);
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
    if (result == ESP_OK) recordFrameMetrics(fb->len);
    esp_camera_fb_return(fb);
    xSemaphoreGive(cameraMutex);

    if (result != ESP_OK) break;
    taskYIELD();
  }

  streamOnline = false;
  measuredFpsX10 = 0;
  xSemaphoreGive(streamClientMutex);
  return result;
}

// ------------------------- 摄像头初始化 -------------------------

static bool tuneOv5640Sensor() {
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) return false;

  detectedSensorPid = sensor->id.PID;
  Serial.printf("Camera sensor PID: 0x%04X%s\n", detectedSensorPid,
                detectedSensorPid == 0x5640 ? " (OV5640)" : " (not OV5640)");

  // 自动曝光和自动白平衡适合车载环境中不断变化的光线。
  // 适度提高对比度和锐度；降噪只设为 1，避免涂抹细节。
  int failures = 0;
  if (sensor->set_brightness) failures += sensor->set_brightness(sensor, 0) != 0;
  if (sensor->set_contrast) failures += sensor->set_contrast(sensor, 1) != 0;
  if (sensor->set_saturation) failures += sensor->set_saturation(sensor, 0) != 0;
  if (sensor->set_sharpness) failures += sensor->set_sharpness(sensor, 1) != 0;
  if (sensor->set_denoise) failures += sensor->set_denoise(sensor, 1) != 0;
  if (sensor->set_whitebal) failures += sensor->set_whitebal(sensor, 1) != 0;
  if (sensor->set_awb_gain) failures += sensor->set_awb_gain(sensor, 1) != 0;
  if (sensor->set_wb_mode) failures += sensor->set_wb_mode(sensor, 0) != 0;
  if (sensor->set_exposure_ctrl) failures += sensor->set_exposure_ctrl(sensor, 1) != 0;
  if (sensor->set_aec2) failures += sensor->set_aec2(sensor, 1) != 0;
  if (sensor->set_ae_level) failures += sensor->set_ae_level(sensor, 0) != 0;
  if (sensor->set_gain_ctrl) failures += sensor->set_gain_ctrl(sensor, 1) != 0;
  if (sensor->set_gainceiling) failures += sensor->set_gainceiling(sensor, GAINCEILING_8X) != 0;
  if (sensor->set_bpc) failures += sensor->set_bpc(sensor, 1) != 0;
  if (sensor->set_wpc) failures += sensor->set_wpc(sensor, 1) != 0;
  if (sensor->set_raw_gma) failures += sensor->set_raw_gma(sensor, 1) != 0;
  if (sensor->set_lenc) failures += sensor->set_lenc(sensor, 1) != 0;
  if (sensor->set_dcw) failures += sensor->set_dcw(sensor, 1) != 0;
  if (sensor->set_vflip) failures += sensor->set_vflip(sensor, 0) != 0;
  if (sensor->set_hmirror) failures += sensor->set_hmirror(sensor, 0) != 0;

  if (failures) Serial.printf("Sensor tuning warnings: %d setting(s) rejected\n", failures);
  return true;
}

static bool initCamera() {
  cameraHasPsram = psramFound();
  cameraMutex = xSemaphoreCreateMutex();
  streamClientMutex = xSemaphoreCreateMutex();
  if (!cameraMutex || !streamClientMutex) {
    Serial.println("Semaphore allocation failed");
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
    // 先按最大可选档分配缓冲，之后才切到默认 VGA，保证运行时可切 SVGA。
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 14;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_CIF;
    config.jpeg_quality = 22;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  const esp_err_t error = esp_camera_init(&config);
  if (error != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", error);
    return false;
  }

  if (!tuneOv5640Sensor()) {
    Serial.println("Camera sensor unavailable after initialization");
    esp_camera_deinit();
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  const uint8_t initialIndex = cameraHasPsram ? PROFILE_BALANCED : PROFILE_FAST;
  const CameraProfile &initial = CAMERA_PROFILES[initialIndex];
  if (!sensor || sensor->set_framesize(sensor, initial.frameSize) != 0 ||
      sensor->set_quality(sensor, initial.jpegQuality) != 0) {
    Serial.println("Default camera profile setup failed");
    esp_camera_deinit();
    return false;
  }
  activeProfileIndex = initialIndex;

  Serial.printf("PSRAM: %s, free=%u bytes; default=%s %ux%u quality=%u\n",
                cameraHasPsram ? "yes" : "no", static_cast<unsigned>(ESP.getFreePsram()),
                initial.id, static_cast<unsigned>(initial.width),
                static_cast<unsigned>(initial.height), static_cast<unsigned>(initial.jpegQuality));
  return true;
}

// -------------------------- HTTP 服务 --------------------------

static void startServers() {
  httpd_config_t pageConfig = HTTPD_DEFAULT_CONFIG();
  pageConfig.server_port = 80;
  pageConfig.max_uri_handlers = 6;
  pageConfig.lru_purge_enable = true;
  pageConfig.stack_size = 6144;
  if (httpd_start(&pageServer, &pageConfig) == ESP_OK) {
    const httpd_uri_t rootUri = {"/", HTTP_GET, rootHandler, nullptr};
    const httpd_uri_t statusUri = {"/status", HTTP_GET, statusHandler, nullptr};
    const httpd_uri_t captureUri = {"/capture", HTTP_GET, captureHandler, nullptr};
    const httpd_uri_t profileGetUri = {"/camera/profile", HTTP_GET, profileGetHandler, nullptr};
    const httpd_uri_t profilePostUri = {"/camera/profile", HTTP_POST, profilePostHandler, nullptr};
    const httpd_uri_t profileOptionsUri = {
        "/camera/profile", HTTP_OPTIONS, profileOptionsHandler, nullptr};
    httpd_register_uri_handler(pageServer, &rootUri);
    httpd_register_uri_handler(pageServer, &statusUri);
    httpd_register_uri_handler(pageServer, &captureUri);
    httpd_register_uri_handler(pageServer, &profileGetUri);
    httpd_register_uri_handler(pageServer, &profilePostUri);
    httpd_register_uri_handler(pageServer, &profileOptionsUri);
  } else {
    Serial.println("Page server start failed");
  }

  httpd_config_t streamConfig = HTTPD_DEFAULT_CONFIG();
  streamConfig.server_port = 81;
  streamConfig.ctrl_port = pageConfig.ctrl_port + 1;
  streamConfig.lru_purge_enable = true;
  streamConfig.stack_size = 8192;
  streamConfig.send_wait_timeout = 5;
  if (httpd_start(&streamServer, &streamConfig) == ESP_OK) {
    const httpd_uri_t streamUri = {"/stream", HTTP_GET, streamHandler, nullptr};
    httpd_register_uri_handler(streamServer, &streamUri);
  } else {
    Serial.println("Stream server start failed");
  }
}

static void configureNetwork() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAPConfig(CAMERA_AP_IP, CAMERA_AP_GATEWAY, CAMERA_AP_SUBNET);
  WiFi.softAP(CAMERA_AP_SSID, CAMERA_AP_PASS, WIFI_CHANNEL, false, 8);
  WiFi.config(CAMERA_IP, CAMERA_GATEWAY, CAMERA_SUBNET);
  WiFi.begin(PRIMARY_SSID, PRIMARY_PASS, WIFI_CHANNEL);
  lastReconnectAt = millis();
  Serial.printf("Camera AP: %s, page: http://192.168.8.1/\n", CAMERA_AP_SSID);
  Serial.printf("Connecting to ESP8266 AP: %s\n", PRIMARY_SSID);
}

void setup() {
  Serial.begin(115200);
  pinMode(FLASH_LED_GPIO_NUM, OUTPUT);
  digitalWrite(FLASH_LED_GPIO_NUM, LOW);

  if (!initCamera()) {
    Serial.println("Camera unavailable; restarting in 5 seconds");
    delay(5000);
    ESP.restart();
  }

  configureNetwork();
  startServers();
  Serial.println("MJPEG: http://192.168.8.1:81/stream");
  Serial.println("Profiles: fast / balanced / clear");
}

void loop() {
  const uint32_t now = millis();
  if (cameraRestartPending && now - cameraRestartRequestedAt >= 1500) {
    Serial.println("Restarting after profile rollback failure");
    ESP.restart();
  }

  static bool announced = false;
  if (WiFi.status() == WL_CONNECTED) {
    if (!announced) {
      Serial.printf("ESP8266 AP connected; alternate page: http://%s/\n",
                    WiFi.localIP().toString().c_str());
      announced = true;
    }
  } else {
    announced = false;
    if (now - lastReconnectAt >= WIFI_RETRY_MS) {
      WiFi.reconnect();
      lastReconnectAt = now;
    }
  }
  delay(20);
}
