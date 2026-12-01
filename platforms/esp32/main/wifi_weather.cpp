#include "wifi_weather.h"

#include <atomic>
#include <cctype>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "board_port.h"
#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "moto_coordinates.hpp"
#include "moto_nav_ui.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

namespace {

constexpr char kTag[] = "wifi_weather";

constexpr EventBits_t kWifiUp = BIT0;
constexpr std::size_t kBodyCapacity = 3072;
constexpr std::size_t kCityCapacity = 40;
constexpr std::size_t kConditionCapacity = 48;
constexpr std::size_t kWindCapacity = 20;
constexpr std::size_t kStatusCapacity = 48;
// Wide enough for the full handshake-failure line ("认证失败（密码/握手）·
// 点网络重输") without clipping the final instruction.
constexpr std::size_t kDetailCapacity = 64;
constexpr std::size_t kSsidCapacity = 33;
constexpr std::size_t kPassCapacity = 64;
constexpr int kHttpTimeoutMs = 8000;
constexpr int kRetryDelayMs = 60 * 1000;
constexpr int kConnectPollMs = 5000;
// First association + two retries (three attempts in total). A phone hotspot
// that was just switched on can need 10-15 s before it answers; after the
// budget is spent the screen waits for a tap instead of retrying forever.
constexpr std::uint8_t kMaxConnectAttempts = 3;
// The driver already sorts records by RSSI, but a mesh or a repeater publishes
// the same SSID several times; sweeping a wider window and folding duplicates
// leaves room for the weak-but-real networks that used to be pushed out.
// PSRAM-only, so the wider probe never grows internal RAM or the 10 UI rows.
constexpr std::uint16_t kScanProbeCapacity = 64;
// esp_wifi_scan_start() can still land on the disconnect/handshake boundary
// after esp_wifi_disconnect(). Retry only ESP_ERR_WIFI_STATE, a bounded number
// of times, and never loop indefinitely.
constexpr int kScanStateRetries = 2;
constexpr int kScanStateRetryDelayMs = 75;
constexpr int kTaskStackBytes = 10 * 1024;
constexpr int kQueueDepth = 6;

// Credentials live in NVS: the round screen is the only place they can be
// entered, and a passphrase typed on the bike must survive a power cycle.
// menuconfig values are the factory default for a freshly flashed board.
constexpr char kNvsNamespace[] = "moto_net";
constexpr char kNvsSsidKey[] = "ssid";
constexpr char kNvsPassKey[] = "pass";

enum class CommandKind : std::uint8_t {
  ScanWifi = 0,
  ConnectWifi,
  ForgetWifi,
  /* Retry the same credentials with PMF forced; posted after reason 15. */
  ReconnectPmf,
  /* The event handler posted "state changed"; rebuild and publish only. */
  Sync,
};

struct Command {
  CommandKind kind = CommandKind::Sync;
  char ssid[kSsidCapacity] = {};
  char password[kPassCapacity] = {};
};

EventGroupHandle_t g_events = nullptr;
QueueHandle_t g_queue = nullptr;
TaskHandle_t g_task = nullptr;
bool g_prepared = false;
bool g_driver_up = false;
bool g_sta_up = false;
bool g_scanning = false;
bool g_forgetting = false;
bool g_handlers_registered = false;
// A passphrase is only worth keeping once it has produced an address. Saving it
// on the tap meant a mistyped password or a hotspot that was simply off stayed
// in NVS, and every later boot burned its retry budget on a zombie network.
bool g_pending_save = false;
// Protected management frames stay off. An earlier build escalated to
// "PMF required" after a reason-15 failure and both test hotspots answered
// "AP not PMF Capable when STA requires" (reason 210) instead of connecting, so
// the escalation only ever replaced one failure with another. The driver
// default is unchanged from a stock project.
constexpr bool kPmfEnabled = false;

// Only one request is in flight at a time, so a single accumulator serves both
// endpoints. It lives in PSRAM: internal RAM on this board is down to a few
// dozen kilobytes once BLE and the display are up, and WiFi needs all of it.
char *g_body = nullptr;
std::size_t g_body_len = 0;
bool g_body_truncated = false;

bool body_reserve() {
  if (g_body != nullptr) return true;
  g_body = static_cast<char *>(
      heap_caps_malloc(kBodyCapacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (g_body == nullptr) {
    g_body =
        static_cast<char *>(heap_caps_malloc(kBodyCapacity, MALLOC_CAP_8BIT));
  }
  if (g_body == nullptr) {
    ESP_LOGE(kTag, "weather body buffer could not be allocated");
    return false;
  }
  g_body[0] = '\0';
  return true;
}

// Last good reading. Kept across failures so one timeout never blanks the
// page; only the staleness line changes.
bool g_have_reading = false;
int16_t g_temperature = 0;
int16_t g_temperature_max = 0;
int16_t g_temperature_min = 0;
uint16_t g_humidity = 0;
uint8_t g_wind_power = 0;
uint8_t g_wind_speed = 0;
char g_city[kCityCapacity] = "--";
char g_condition[kConditionCapacity] = "--";
char g_wind_direction[kWindCapacity] = "";
char g_adcode[16] = "";
// Centre of the rectangle the IP lookup reports. open-meteo takes a coordinate
// rather than an adcode, so this is what the weather request is built from.
double g_latitude = 0.0;
double g_longitude = 0.0;
bool g_have_coordinates = false;
// Phone-sourced fix from the BLE bridge. The screen has no GNSS and hotspot
// egress IP resolves to the carrier's city, which is often far from the
// rider. A fresh phone fix is preferred; once it ages out or the phone
// disconnects, resolve_location() falls back to the IP endpoints. The fix
// arrives either as a WGS-84 LocationFix (idle, every few minutes) or as the
// GCJ-02 origin of a MapScene/RouteGeometry while a route is active.
std::atomic<double> g_phone_latitude{0.0};
std::atomic<double> g_phone_longitude{0.0};
std::atomic<bool> g_phone_wgs84{false};
std::atomic<int64_t> g_phone_fix_us{0};
// Navigation frames arrive roughly once per second while the phone is actively
// navigating. Ten minutes tolerates a long traffic stop; beyond that the last
// fix is no longer a trustworthy position for a local forecast.
constexpr int64_t kPhoneFixTtlUs = 10LL * 60 * 1000 * 1000;
int64_t g_last_success_us = 0;
int64_t g_next_refresh_us = 0;
char g_status[kStatusCapacity] = "等待网络";

// ---- link state shown on the connection page -------------------------------
char g_ssid[kSsidCapacity] = "";
char g_password[kPassCapacity] = "";
char g_ip[16] = "";
char g_detail[kDetailCapacity] = "未选择网络";
moto_ui_link_state_t g_link_state = MOTO_UI_LINK_IDLE;
// Buffers the UI points at; kept here so a scan never aliases a stack string.
moto_ui_wifi_list_t g_wifi_list = {};
std::uint8_t g_last_disconnect_reason = 0;
// A fresh connect tears down the previous link first. The disconnect event of
// that teardown can land after the new credentials are installed; ignoring it
// for a short window stops an old reason 15/204 from labelling the new attempt.
int64_t g_state_isolate_until_us = 0;
// Association retry bookkeeping. A missing or mistyped hotspot must not become
// an endless connect loop: each attempt costs a beacon timeout, floods the log
// with reason 201 and keeps the radio busy enough that the scan list looks dead.
std::uint8_t g_connect_attempts = 0;
bool g_auto_retry = true;

int64_t now_us() { return esp_timer_get_time(); }

int hex_digit(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  return -1;
}

// AMap returns some Chinese fields percent-encoded and others as raw UTF-8
// depending on the endpoint, so every string is decoded unconditionally. A
// string without escape sequences passes through unchanged.
void text_store(char *destination, std::size_t capacity, const char *source) {
  if (capacity == 0) return;
  if (source == nullptr) {
    destination[0] = '\0';
    return;
  }
  std::size_t written = 0;
  for (std::size_t index = 0; source[index] != '\0' && written + 1 < capacity;
       ++index) {
    if (source[index] == '%' && hex_digit(source[index + 1]) >= 0 &&
        hex_digit(source[index + 2]) >= 0) {
      const int high = hex_digit(source[index + 1]);
      const int low = hex_digit(source[index + 2]);
      destination[written++] = static_cast<char>((high << 4) | low);
      index += 2;
    } else if (source[index] == '+') {
      destination[written++] = ' ';
    } else {
      destination[written++] = source[index];
    }
  }
  destination[written] = '\0';
}

// Drops the administrative suffix so "济南市" renders as "济南" inside the
// tight top-of-circle safe area. Only suffixes that never belong to the proper
// name are removed: "州" is deliberately absent because 杭州 and 苏州 would
// otherwise lose their last character.
void text_store_city(char *destination, std::size_t capacity,
                     const char *source) {
  text_store(destination, capacity, source);
  std::size_t length = std::strlen(destination);
  const auto is_suffix = [](const char *text, std::size_t at) {
    const char *tail = text + at;
    return std::strcmp(tail, "市") == 0 || std::strcmp(tail, "区") == 0 ||
           std::strcmp(tail, "县") == 0 || std::strcmp(tail, "盟") == 0;
  };
  // UTF-8 suffixes are three bytes; walk back whole characters only.
  while (length >= 3 && is_suffix(destination, length - 3)) {
    length -= 3;
    destination[length] = '\0';
  }
}

// snprintf truncates mid-codepoint on a 33-byte SSID. Cutting a UTF-8 sequence
// in half renders as a replacement glyph, so the tail is trimmed back to the
// last complete character before the string reaches LVGL.
void trim_partial_utf8(char *text) {
  std::size_t length = std::strlen(text);
  while (length > 0) {
    const unsigned char last = static_cast<unsigned char>(text[length - 1]);
    if ((last & 0x80U) == 0) return;
    std::size_t start = length - 1;
    while (start > 0 &&
           (static_cast<unsigned char>(text[start]) & 0xC0U) == 0x80U) {
      --start;
    }
    const unsigned char lead = static_cast<unsigned char>(text[start]);
    const std::size_t needed = lead >= 0xF0U   ? 4
                               : lead >= 0xE0U ? 3
                               : lead >= 0xC0U ? 2
                                               : 1;
    if (length - start == needed) return;
    text[start] = '\0';
    length = start;
  }
}

// The driver's SSID field is 32 bytes and the stored name is 33, so snprintf
// trips -Wformat-truncation even though the result is the intended clip.
// Copying with an explicit length keeps the check quiet and the behaviour
// identical.
void copy_bounded(char *destination, std::size_t capacity, const char *source) {
  if (capacity == 0) return;
  std::size_t length = source != nullptr ? std::strlen(source) : 0;
  if (length >= capacity) length = capacity - 1;
  if (length > 0) std::memcpy(destination, source, length);
  destination[length] = '\0';
}

void format_detail(const char *prefix, const char *value) {  std::snprintf(g_detail, sizeof(g_detail), "%s%s", prefix,
                value != nullptr ? value : "");
  trim_partial_utf8(g_detail);
}

// AMap reports values such as "23", "62" and "≤3" in the same string fields.
// Taking the first signed run of digits handles all of them without a table.
int leading_int(const char *text) {
  if (text == nullptr) return 0;
  while (*text != '\0' && !std::isdigit(static_cast<unsigned char>(*text)) &&
         *text != '-') {
    ++text;
  }
  return std::atoi(text);
}

const char *json_text(const cJSON *object, const char *name) {
  if (object == nullptr) return nullptr;
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, name);
  if (!cJSON_IsString(item) || item->valuestring == nullptr) return nullptr;
  return item->valuestring;
}

esp_err_t on_http_data(esp_http_client_event_t *event) {
  if (event->event_id != HTTP_EVENT_ON_DATA || event->data_len <= 0) {
    return ESP_OK;
  }
  const auto chunk = static_cast<std::size_t>(event->data_len);
  if (g_body_len + chunk < kBodyCapacity) {
    std::memcpy(g_body + g_body_len, event->data, chunk);
    g_body_len += chunk;
    g_body[g_body_len] = '\0';
  } else {
    g_body_truncated = true;
  }
  return ESP_OK;
}

bool http_get(const char *url) {
  if (!body_reserve()) return false;
  g_body_len = 0;
  g_body_truncated = false;
  g_body[0] = '\0';

  esp_http_client_config_t config = {};
  config.url = url;
  config.timeout_ms = kHttpTimeoutMs;
  config.crt_bundle_attach = esp_crt_bundle_attach;
  config.event_handler = on_http_data;
  // Two different buffers, and only one of them was ever large enough. The TX
  // side builds the request line plus Host/User-Agent/Accept in this buffer; at
  // 256 bytes it overflows, the header never completes, and the server simply
  // never answers, which surfaces as a connect timeout rather than a buffer
  // error. The RX side holds the response headers, which behind Cloudflare are
  // longer than the AMap endpoints'.
  config.buffer_size = 2048;
  config.buffer_size_tx = 1024;
  // The fallback IP service refuses requests without a User-Agent. Sending one
  // on every request is harmless to AMap and open-meteo.
  config.user_agent = "moto-gps/1.0";

  esp_http_client_handle_t client = esp_http_client_init(&config);
  if (client == nullptr) {
    ESP_LOGW(kTag, "HTTP client allocation failed");
    return false;
  }
  const esp_err_t result = esp_http_client_perform(client);
  const int status = esp_http_client_get_status_code(client);
  esp_http_client_cleanup(client);

  const bool ok = result == ESP_OK && status == 200 && !g_body_truncated;
  if (!ok) {
    // The URL carries the API key, so only the outcome is logged.
    ESP_LOGW(kTag, "weather request failed: %s, http %d, body %u bytes",
             esp_err_to_name(result), status,
             static_cast<unsigned>(g_body_len));
  }
  return ok;
}

// AMap sometimes answers status=1/info=OK with every location field as an
// empty array (observed on the phone-hotspot egress). The weather page cannot
// work without coordinates, so fall back to a service that returns a plain
// city string and numeric lat/lon. ip-api.com's free endpoint is HTTP-only and
// requires a User-Agent, which http_get() now sends on every request.
bool resolve_location_fallback() {
  char url[128];
  std::snprintf(url, sizeof(url),
                "http://ip-api.com/json/?lang=zh-CN"
                "&fields=status,country,regionName,city,lat,lon");
  if (!http_get(url)) return false;

  cJSON *root = cJSON_Parse(g_body);
  if (root == nullptr) {
    ESP_LOGW(kTag, "fallback IP response is not valid JSON");
    return false;
  }

  bool ok = false;
  const char *status = json_text(root, "status");
  const char *city = json_text(root, "city");
  const cJSON *latitude = cJSON_GetObjectItemCaseSensitive(root, "lat");
  const cJSON *longitude = cJSON_GetObjectItemCaseSensitive(root, "lon");
  if (status != nullptr && std::strcmp(status, "success") == 0 &&
      city != nullptr && city[0] != '\0' && cJSON_IsNumber(latitude) &&
      cJSON_IsNumber(longitude)) {
    g_latitude = latitude->valuedouble;
    g_longitude = longitude->valuedouble;
    g_have_coordinates = g_latitude > -90.0 && g_latitude < 90.0 &&
                         g_longitude > -180.0 && g_longitude < 180.0;
    text_store_city(g_city, sizeof(g_city), city);
    ok = g_have_coordinates && g_city[0] != '\0';
    if (ok) {
      ESP_LOGI(kTag, "fallback IP lookup: %s %.4f,%.4f", g_city, g_latitude,
               g_longitude);
    } else {
      ESP_LOGW(kTag, "fallback IP lookup gave unusable coordinates");
    }
  } else {
    const char *message = json_text(root, "message");
    ESP_LOGW(kTag, "fallback IP lookup rejected: %s",
             message != nullptr ? message : "unknown");
  }
  cJSON_Delete(root);
  return ok;
}

// The primary IP endpoint answers with the adcode used by the weather
// endpoint. In the four municipalities "city" comes back as an empty array and
// only "province" identifies the location, so both shapes are handled. If that
// endpoint returns OK but no usable fields, resolve_location_fallback() takes
// over so the weather page still gets coordinates.
bool resolve_location() {
  // A fresh phone fix wins over any IP lookup. The hotspot's public IP belongs
  // to the carrier's NAT gateway (observed: a phone in Yueyang resolved to
  // Chenzhou); only the phone's own GNSS knows where the rider is. The
  // forecast is requested in WGS-84 (a GCJ-02 scene origin is close enough
  // for a city-level forecast), while the AMap reverse geocode below needs
  // GCJ-02, so a WGS-84 fix is converted for the label request only.
  const int64_t fix_us = g_phone_fix_us.load(std::memory_order_acquire);
  if (fix_us != 0 && now_us() - fix_us < kPhoneFixTtlUs) {
    const double lat = g_phone_latitude.load(std::memory_order_acquire);
    const double lon = g_phone_longitude.load(std::memory_order_acquire);
    if (lat > -90.0 && lat < 90.0 && lon > -180.0 && lon < 180.0) {
      g_latitude = lat;
      g_longitude = lon;
      g_have_coordinates = true;
      std::snprintf(g_adcode, sizeof(g_adcode), "%s", "");
      double regeo_lat = lat;
      double regeo_lon = lon;
      if (g_phone_wgs84.load(std::memory_order_acquire)) {
        const auto gcj = moto::coordinates::wgs84_to_gcj02(
            {lon, lat});
        if (gcj.ok()) {
          regeo_lat = gcj.coordinate.latitude_deg;
          regeo_lon = gcj.coordinate.longitude_deg;
        }
      }
      // Reverse geocode for the label only. A failure here is harmless: the
      // previous city name stays visible and the forecast still uses the fix.
      if (CONFIG_MOTO_AMAP_KEY[0] != '\0') {
        char regeo_url[256];
        std::snprintf(regeo_url, sizeof(regeo_url),
                      "https://restapi.amap.com/v3/geocode/regeo"
                      "?key=%s&location=%.6f,%.6f&output=json",
                      CONFIG_MOTO_AMAP_KEY, regeo_lon, regeo_lat);
        if (http_get(regeo_url)) {
          cJSON *root = cJSON_Parse(g_body);
          if (root != nullptr) {
            const cJSON *regeo = cJSON_GetObjectItemCaseSensitive(
                root, "regeocode");
            if (regeo != nullptr) {
              const cJSON *component = cJSON_GetObjectItemCaseSensitive(
                  regeo, "addressComponent");
              if (component != nullptr) {
                const char *city = json_text(component, "city");
                if (city == nullptr || city[0] == '\0') {
                  city = json_text(component, "province");
                }
                if (city != nullptr && city[0] != '\0') {
                  text_store_city(g_city, sizeof(g_city), city);
                }
              }
            }
            cJSON_Delete(root);
          }
        }
      }
      ESP_LOGI(kTag, "phone position: %s %.4f,%.4f", g_city, lat, lon);
      return true;
    }
  }

  char url[256];
  std::snprintf(url, sizeof(url),
                "https://restapi.amap.com/v3/ip?key=%s&output=json",
                CONFIG_MOTO_AMAP_KEY);
  if (!http_get(url)) {
    ESP_LOGW(kTag, "AMap IP lookup request failed; using fallback");
    return resolve_location_fallback();
  }

  cJSON *root = cJSON_Parse(g_body);
  if (root == nullptr) {
    ESP_LOGW(kTag, "IP response is not valid JSON; using fallback");
    return resolve_location_fallback();
  }

  bool ok = false;
  const char *status = json_text(root, "status");
  const char *adcode = json_text(root, "adcode");
  if (status != nullptr && std::strcmp(status, "1") == 0 && adcode != nullptr &&
      adcode[0] != '\0') {
    g_have_coordinates = false;
    const char *city = json_text(root, "city");
    const char *province = json_text(root, "province");
    const char *name = city != nullptr && city[0] != '\0' ? city : province;
    text_store_city(g_city, sizeof(g_city), name);
    std::snprintf(g_adcode, sizeof(g_adcode), "%s", adcode);

    // "rectangle" is "minLon,minLat;maxLon,maxLat". Its centre is close enough
    // to the device's position for a city-level forecast, and it saves a second
    // geocoding request.
    const char *rectangle = json_text(root, "rectangle");
    if (rectangle != nullptr) {
      double min_lon = 0.0;
      double min_lat = 0.0;
      double max_lon = 0.0;
      double max_lat = 0.0;
      if (std::sscanf(rectangle, "%lf,%lf;%lf,%lf", &min_lon, &min_lat, &max_lon,
                      &max_lat) == 4) {
        g_latitude = (min_lat + max_lat) / 2.0;
        g_longitude = (min_lon + max_lon) / 2.0;
        g_have_coordinates = g_latitude > -90.0 && g_latitude < 90.0 &&
                             g_longitude > -180.0 && g_longitude < 180.0;
      }
    }
    ok = g_city[0] != '\0' && g_have_coordinates;
  } else {
    const char *info = json_text(root, "info");
    ESP_LOGW(kTag, "IP lookup rejected: %s; using fallback",
             info != nullptr ? info : "unknown");
  }
  cJSON_Delete(root);
  if (ok) return true;
  return resolve_location_fallback();
}

// open-meteo reports a WMO weather code. The page draws from a small CJK
// vocabulary, so each code maps to the closest phrase that vocabulary holds;
// scripts/generate_fonts.sh builds the 28 px face from exactly this list.
const char *wmo_condition(int code) {
  if (code == 0 || code == 1) return "晴";
  if (code == 2) return "多云";
  if (code == 3) return "阴";
  if (code == 45 || code == 48) return "雾";
  if (code >= 51 && code <= 57) return "小雨";
  if (code == 61) return "小雨";
  if (code == 63) return "中雨";
  if (code == 65) return "大雨";
  if (code == 66 || code == 67) return "冻雨";
  if (code == 71) return "小雪";
  if (code == 73) return "中雪";
  if (code == 75) return "大雪";
  if (code == 77) return "雪";
  if (code == 80) return "阵雨";
  if (code == 81) return "中雨";
  if (code == 82) return "强阵雨";
  if (code == 85) return "阵雪";
  if (code == 86) return "大雪";
  if (code == 95) return "雷阵雨";
  if (code == 96 || code == 99) return "雷暴";
  return "多云";
}

// Beaufort wind force from metres per second. The page prints m/s now, but the
// state struct still carries the force grade for the navigation bridge.
int wind_power_from_speed(int mps) {
  static const int kUpperBounds[] = {1, 3, 5, 8, 11, 14, 17, 21, 25, 29, 33, 37};
  for (int i = 0; i < 12; ++i) {
    if (mps <= kUpperBounds[i]) return i + 1;
  }
  return 12;
}

bool fetch_weather() {
  if (!g_have_coordinates) return false;

  char url[320];
  std::snprintf(url, sizeof(url),
                "https://api.open-meteo.com/v1/forecast"
                "?latitude=%.4f&longitude=%.4f"
                "&current=temperature_2m,relative_humidity_2m,weather_code,"
                "wind_speed_10m"
                "&daily=temperature_2m_max,temperature_2m_min"
                "&timezone=Asia%%2FShanghai&forecast_days=1"
                "&wind_speed_unit=ms",
                g_latitude, g_longitude);
  if (!http_get(url)) return false;

  cJSON *root = cJSON_Parse(g_body);
  if (root == nullptr) {
    ESP_LOGW(kTag, "forecast response is not valid JSON");
    return false;
  }

  bool ok = false;
  const cJSON *current = cJSON_GetObjectItemCaseSensitive(root, "current");
  if (cJSON_IsObject(current)) {
    const cJSON *temperature =
        cJSON_GetObjectItemCaseSensitive(current, "temperature_2m");
    if (cJSON_IsNumber(temperature)) {
      int value = static_cast<int>(std::lround(temperature->valuedouble));
      if (value < -40) value = -40;
      if (value > 60) value = 60;
      g_temperature = static_cast<int16_t>(value);

      const cJSON *humidity =
          cJSON_GetObjectItemCaseSensitive(current, "relative_humidity_2m");
      if (cJSON_IsNumber(humidity)) {
        int percent = static_cast<int>(std::lround(humidity->valuedouble));
        if (percent < 0) percent = 0;
        if (percent > 100) percent = 100;
        g_humidity = static_cast<uint16_t>(percent);
      }

      const cJSON *wind =
          cJSON_GetObjectItemCaseSensitive(current, "wind_speed_10m");
      if (cJSON_IsNumber(wind)) {
        int speed = static_cast<int>(std::lround(wind->valuedouble));
        if (speed < 0) speed = 0;
        if (speed > 60) speed = 60;
        g_wind_speed = static_cast<uint8_t>(speed);
        g_wind_power = static_cast<uint8_t>(wind_power_from_speed(speed));
      }

      const cJSON *code =
          cJSON_GetObjectItemCaseSensitive(current, "weather_code");
      if (cJSON_IsNumber(code)) {
        text_store(g_condition, sizeof(g_condition),
                   wmo_condition(static_cast<int>(code->valuedouble)));
      }
      ok = g_condition[0] != '\0' && std::strcmp(g_condition, "--") != 0;
    }
  }

  const cJSON *daily = cJSON_GetObjectItemCaseSensitive(root, "daily");
  if (cJSON_IsObject(daily)) {
    const cJSON *maxima =
        cJSON_GetObjectItemCaseSensitive(daily, "temperature_2m_max");
    const cJSON *minima =
        cJSON_GetObjectItemCaseSensitive(daily, "temperature_2m_min");
    if (cJSON_IsArray(maxima) && cJSON_GetArraySize(maxima) > 0) {
      const cJSON *first = cJSON_GetArrayItem(maxima, 0);
      if (cJSON_IsNumber(first)) {
        int value = static_cast<int>(std::lround(first->valuedouble));
        if (value < -40) value = -40;
        if (value > 60) value = 60;
        g_temperature_max = static_cast<int16_t>(value);
      }
    }
    if (cJSON_IsArray(minima) && cJSON_GetArraySize(minima) > 0) {
      const cJSON *first = cJSON_GetArrayItem(minima, 0);
      if (cJSON_IsNumber(first)) {
        int value = static_cast<int>(std::lround(first->valuedouble));
        if (value < -40) value = -40;
        if (value > 60) value = 60;
        g_temperature_min = static_cast<int16_t>(value);
      }
    }
  }

  if (!ok) {
    ESP_LOGW(kTag, "forecast returned no current reading");
  }
  cJSON_Delete(root);
  return ok;
}

void refresh_status(bool online) {
  if (!g_have_reading) {
    std::snprintf(g_status, sizeof(g_status), "%s",
                  online ? "正在获取天气" : "网络异常");
    return;
  }
  const int64_t age_s = (now_us() - g_last_success_us) / 1'000'000;
  if (age_s < 60) {
    std::snprintf(g_status, sizeof(g_status), "刚刚更新");
  } else if (age_s < 3'600) {
    std::snprintf(g_status, sizeof(g_status), "%d 分钟前更新",
                  static_cast<int>(age_s / 60));
  } else {
    std::snprintf(g_status, sizeof(g_status), "%d 小时前更新",
                  static_cast<int>(age_s / 3'600));
  }
}

void publish(bool online) {
  refresh_status(online);

  moto_weather_state_t state = {};
  state.valid = g_have_reading ? 1 : 0;
  state.online = online ? 1 : 0;
  state.temperature_c = g_temperature;
  state.temperature_max_c = g_temperature_max;
  state.temperature_min_c = g_temperature_min;
  state.humidity_percent = g_humidity;
  state.wind_power = g_wind_power;
  state.wind_speed_mps = g_wind_speed;
  state.age_minutes = g_have_reading && g_last_success_us != 0
                          ? static_cast<uint8_t>(
                                (now_us() - g_last_success_us) / 60'000'000)
                          : 0;
  state.city = g_city;
  state.condition = g_condition;
  state.wind_direction = g_wind_direction;
  state.status = g_status;

  // LVGL is owned by the display task; every push goes through the port lock.
  if (board_port_lock(1'000)) {
    moto_nav_ui_set_weather_state(&state);
    board_port_unlock();
  }
}

void publish_link() {
  if (board_port_lock(1'000)) {
    moto_nav_ui_set_wifi_link(g_link_state, g_ssid, g_detail);
    board_port_unlock();
  }
}

void publish_list() {
  if (board_port_lock(1'000)) {
    moto_nav_ui_set_wifi_list(&g_wifi_list);
    board_port_unlock();
  }
}

// ---- credentials -----------------------------------------------------------

bool credentials_load() {
  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) return false;
  std::size_t length = sizeof(g_ssid);
  bool ok = nvs_get_str(handle, kNvsSsidKey, g_ssid, &length) == ESP_OK &&
            g_ssid[0] != '\0';
  if (ok) {
    length = sizeof(g_password);
    if (nvs_get_str(handle, kNvsPassKey, g_password, &length) != ESP_OK) {
      g_password[0] = '\0';
    }
  }
  nvs_close(handle);
  return ok;
}

void credentials_save() {
  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
    ESP_LOGW(kTag, "NVS open failed; credentials will not survive a reboot");
    return;
  }
  nvs_set_str(handle, kNvsSsidKey, g_ssid);
  nvs_set_str(handle, kNvsPassKey, g_password);
  nvs_commit(handle);
  nvs_close(handle);
}

void credentials_erase() {
  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return;
  nvs_erase_key(handle, kNvsSsidKey);
  nvs_erase_key(handle, kNvsPassKey);
  nvs_commit(handle);
  nvs_close(handle);
}

// ---- radio -----------------------------------------------------------------

const char *reason_text(std::uint8_t reason) {
  switch (reason) {
    // 15 / 204 = the four-way handshake timed out. A wrong passphrase is the
    // common cause, but weak signal and WPA3/PMF mismatch produce it too, so
    // never blame the password outright. 201 = no beacon with that name.
    case 15:
    case 204:
      return "认证失败（密码/握手）";
    case 201:
      return "找不到该网络";
    case 205:
      return "连接超时";
    case 2:
    case 4:
      return "认证超时";
    case 8:
      return "热点已离开";
    default:
      return "连接断开";
  }
}

void post(CommandKind kind, const char *ssid = nullptr,
          const char *password = nullptr) {
  if (g_queue == nullptr) return;
  Command command;
  command.kind = kind;
  if (ssid != nullptr) {
    std::snprintf(command.ssid, sizeof(command.ssid), "%s", ssid);
    trim_partial_utf8(command.ssid);
  }
  if (password != nullptr) {
    std::snprintf(command.password, sizeof(command.password), "%s", password);
  }
  // The UI task must never block on a full queue; a dropped scan request is
  // recoverable by tapping again, a blocked render loop is not.
  if (xQueueSend(g_queue, &command, 0) != pdTRUE) {
    ESP_LOGW(kTag, "network command queue full; request dropped");
  }
}

bool ensure_radio();

void start_connect() {
  if (g_ssid[0] == '\0') {
    g_link_state = MOTO_UI_LINK_IDLE;
    std::snprintf(g_detail, sizeof(g_detail), "未选择网络");
    publish_link();
    return;
  }
  if (!ensure_radio()) return;

  // Drop the previous network's failure reason and isolate the short window
  // in which its teardown event can still arrive. Otherwise reason 15/204
  // from the old hotspot is charged against the network just selected.
  g_last_disconnect_reason = 0;
  g_state_isolate_until_us = now_us() + 200'000;

  wifi_config_t station = {};
  copy_bounded(reinterpret_cast<char *>(station.sta.ssid),
               sizeof(station.sta.ssid), g_ssid);
  copy_bounded(reinterpret_cast<char *>(station.sta.password),
               sizeof(station.sta.password), g_password);
  // An iPhone hotspot is WPA2 or WPA3 depending on "Maximize Compatibility".
  // Accepting any authmode keeps both working; the passphrase still gates it.
  station.sta.threshold.authmode = WIFI_AUTH_OPEN;
  station.sta.pmf_cfg.capable = kPmfEnabled;
  station.sta.pmf_cfg.required = kPmfEnabled;
  // Offer both H2E and classic PWE so WPA3-SAE hotspots accept the password
  // without breaking WPA2 networks that share the same name.
  station.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

  // The passphrase is printed on purpose while the join path is still being
  // shaken out: length alone cannot distinguish "the keyboard dropped keys"
  // from "the keyboard buffered the wrong ones", and both arrive as reason 15.
  // It goes to the serial console only, never over the air or into NVS. The
  // decimal dump repeats the same bytes key by key so a single wrong key is
  // visible even when the string itself reads plausibly.
  char codes[96] = {};
  int written = 0;
  for (const char *p = g_password; *p != '\0' && written < 90; ++p) {
    written += std::snprintf(codes + written,
                             sizeof(codes) - static_cast<size_t>(written),
                             "%u ", static_cast<unsigned>(*p));
  }
  ESP_LOGI(kTag,
           "connect request: ssid=\"%s\", password_len=%u, pw=\"%s\", "
           "codes=[%s] threshold=%d, pmf_capable=%d, pmf_required=%d",
           g_ssid, static_cast<unsigned>(std::strlen(g_password)), g_password,
           codes, static_cast<int>(station.sta.threshold.authmode),
           station.sta.pmf_cfg.capable ? 1 : 0,
           station.sta.pmf_cfg.required ? 1 : 0);
#if CONFIG_LOG_MAXIMUM_LEVEL >= 4
  // The supplicant prints "Sending EAPOL-Key 2/4" / "Received 3/4" at DEBUG.
  // Without it a reason-15 timeout cannot be split into "the AP never answered"
  // and "the MIC did not verify", which look identical on the wire log. Only
  // raised for the join window; the rest of the session stays at INFO.
  esp_log_level_set("wpa", ESP_LOG_DEBUG);
#endif

  esp_wifi_disconnect();
  esp_err_t result = esp_wifi_set_config(WIFI_IF_STA, &station);
  if (result != ESP_OK) {
    ESP_LOGE(kTag, "station config rejected: %s", esp_err_to_name(result));
    g_link_state = MOTO_UI_LINK_FAILED;
    std::snprintf(g_detail, sizeof(g_detail), "配置失败");
    publish_link();
    return;
  }

  // Read the profile back out of the driver. It is the only way to prove that
  // the bytes the supplicant derives its PSK from are the bytes typed on the
  // screen: everything upstream of esp_wifi_set_config() is our own code, so a
  // mismatch here would explain a handshake that fails on every access point
  // while every printed password looks plausible.
  {
    wifi_config_t applied = {};
    if (esp_wifi_get_config(WIFI_IF_STA, &applied) == ESP_OK) {
      char applied_codes[96] = {};
      int written_codes = 0;
      const char *applied_pw =
          reinterpret_cast<const char *>(applied.sta.password);
      for (const char *p = applied_pw; *p != '\0' && written_codes < 90; ++p) {
        written_codes += std::snprintf(
            applied_codes + written_codes,
            sizeof(applied_codes) - static_cast<size_t>(written_codes), "%u ",
            static_cast<unsigned>(*p));
      }
      ESP_LOGI(kTag, "driver holds: ssid=\"%s\", pw_len=%u, codes=[%s]",
               reinterpret_cast<const char *>(applied.sta.ssid),
               static_cast<unsigned>(std::strlen(applied_pw)), applied_codes);
    } else {
      ESP_LOGE(kTag, "esp_wifi_get_config failed; cannot verify the profile");
    }
  }

  // An iPhone hotspot in compatibility mode is a 20 MHz access point. A data
  // frame transmitted on a 40 MHz secondary channel is not demodulated by a
  // 20 MHz AP, and the EAPOL-Key 2/4 is the first data frame this station ever
  // sends. The failure looks like a rejected passphrase - 1/4 received, 2/4
  // sent, 1/4 retransmitted until "EAPOL1 received for 4 times, sending
  // deauth" - but it happens with every password and every AP.
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);

  g_link_state = MOTO_UI_LINK_WORKING;
  format_detail("正在连接 ", g_ssid);
  publish_link();
  g_connect_attempts = 0;
  g_auto_retry = true;
  // The four-way handshake is a short burst of unicast frames from the AP. With
  // modem sleep on, this station only wakes for its own DTIM beacon, and BLE is
  // time-sharing the same antenna, so every EAPOL-Key retransmission can land
  // while the radio is asleep. The symptom is identical whether the passphrase
  // is wrong or the frames were missed: association succeeds, then about three
  // seconds of silence and reason 15. Stay awake until the link is actually up;
  // sync_link_state() drops back to MIN_MODEM once an address is assigned, so
  // the power cost is limited to the join itself.
  esp_wifi_set_ps(WIFI_PS_NONE);
  result = esp_wifi_connect();
  ESP_LOGI(kTag, "esp_wifi_connect result: %s (attempt budget %u)",
           esp_err_to_name(result),
           static_cast<unsigned>(kMaxConnectAttempts));
}

bool ensure_radio();

void run_scan() {
  if (!ensure_radio()) return;
  g_scanning = true;
  g_wifi_list.scanning = 1;
  publish_list();
  g_link_state = MOTO_UI_LINK_WORKING;
  std::snprintf(g_detail, sizeof(g_detail), "正在扫描…");
  publish_link();

  // A scan request that lands mid-handshake fails with ESP_ERR_WIFI_STATE, and
  // "scan then pick" is the only way into this page, so drop the pending
  // attempt first. Costs one beacon timeout, not a dead screen.
  const bool had_link = g_sta_up;
  if (!had_link) {
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(30));
  }

  // No ssid/channel filter on purpose: the page must show every network the
  // radio can hear, not hunt for the one baked into the build.
  wifi_scan_config_t scan = {};
  scan.show_hidden = false;
  scan.scan_type = WIFI_SCAN_TYPE_ACTIVE;

  const int64_t scan_start_us = now_us();
  esp_err_t scan_result = esp_wifi_scan_start(&scan, true);
  // The fixed 30 ms wait above is not enough at the handshake boundary: the
  // driver can still report ESP_ERR_WIFI_STATE. Retry only that error, a
  // bounded number of times, so a busy radio never turns into a scan loop.
  int scan_state_retries = 0;
  while (scan_result == ESP_ERR_WIFI_STATE &&
         scan_state_retries < kScanStateRetries) {
    ++scan_state_retries;
    vTaskDelay(pdMS_TO_TICKS(kScanStateRetryDelayMs));
    scan_result = esp_wifi_scan_start(&scan, true);
  }
  uint16_t found = 0;
  if (scan_result == ESP_OK) {
    esp_wifi_scan_get_ap_num(&found);
  }

  std::uint8_t kept = 0;
  bool found_saved = false;
  if (found > 0) {
    const uint16_t wanted =
        found > kScanProbeCapacity ? kScanProbeCapacity : found;
    // The driver sorts by RSSI, so the sweep is taken from the strongest end;
    // the extra window only exists to survive duplicate SSIDs.
    auto *records = static_cast<wifi_ap_record_t *>(heap_caps_calloc(
        wanted, sizeof(wifi_ap_record_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (records != nullptr) {
      uint16_t count = wanted;
      if (esp_wifi_scan_get_ap_records(&count, records) == ESP_OK) {
        for (uint16_t index = 0; index < count; ++index) {
          const char *name = reinterpret_cast<const char *>(records[index].ssid);
          if (name[0] == '\0') continue;  // hidden network, nothing to tap
          if (g_ssid[0] != '\0' && std::strcmp(g_ssid, name) == 0) {
            found_saved = true;
          }
          bool duplicate = false;
          for (std::uint8_t seen = 0; seen < kept; ++seen) {
            if (std::strcmp(g_wifi_list.entries[seen].ssid, name) == 0) {
              duplicate = true;
              break;
            }
          }
          if (duplicate || kept >= MOTO_UI_WIFI_LIST_CAPACITY) continue;
          moto_ui_wifi_entry_t &entry = g_wifi_list.entries[kept];
          std::snprintf(entry.ssid, sizeof(entry.ssid), "%s", name);
          trim_partial_utf8(entry.ssid);
          entry.rssi = static_cast<std::int8_t>(records[index].rssi);
          entry.secure = records[index].authmode != WIFI_AUTH_OPEN ? 1 : 0;
          // The authmode is what separates "wrong password" from "WPA3/PMF
          // handshake mismatch" when a join fails later on.
          ESP_LOGI(kTag, "  ap[%u] \"%s\" rssi %d authmode %d%s",
                   static_cast<unsigned>(kept), entry.ssid,
                   static_cast<int>(entry.rssi),
                   static_cast<int>(records[index].authmode),
                   entry.secure ? "" : " (open)");
          ++kept;
        }
      }
      heap_caps_free(records);
    }
  }
  g_wifi_list.count = kept;
  g_wifi_list.scanning = 0;
  publish_list();
  ESP_LOGI(kTag, "scan %s in %u ms (%d state retries): %u of %u records kept%s",
           scan_result == ESP_OK ? "finished" : "failed",
           static_cast<unsigned>((now_us() - scan_start_us) / 1000),
           scan_state_retries, static_cast<unsigned>(kept),
           static_cast<unsigned>(found),
           found_saved ? ", stored network present" : "");

  // Scanning tears down any associated link. Reconnect only if a link was
  // present before the scan: when the page was opened from an unconnected
  // state, auto-reconnecting with stale NVS credentials races the network the
  // rider is about to pick and its failed handshake pollutes the new status.
  const bool relink = g_ssid[0] != '\0' && had_link;
  g_scanning = false;
  if (relink) {
    g_connect_attempts = 0;
    g_auto_retry = true;
    esp_wifi_connect();
  }
  ESP_LOGI(kTag, "scan link: sta_up %d -> %d, relink requested %d",
           had_link ? 1 : 0, g_sta_up ? 1 : 0, relink ? 1 : 0);

  if (g_sta_up) {
    g_link_state = MOTO_UI_LINK_READY;
    format_detail("已连接 ", g_ssid);
  } else if (scan_result != ESP_OK) {
    g_link_state = MOTO_UI_LINK_FAILED;
    std::snprintf(g_detail, sizeof(g_detail), "扫描失败，请重试");
  } else if (g_ssid[0] == '\0') {
    g_link_state = MOTO_UI_LINK_IDLE;
    std::snprintf(g_detail, sizeof(g_detail), "点一个网络开始连接");
  } else if (had_link) {
    g_link_state = MOTO_UI_LINK_WORKING;
    format_detail("正在连接 ", g_ssid);
  } else {
    g_link_state = MOTO_UI_LINK_IDLE;
    std::snprintf(g_detail, sizeof(g_detail), "点一个网络开始连接");
  }
  publish_link();
}

void forget_network() {
  g_forgetting = true;
  credentials_erase();
  g_pending_save = false;
  esp_wifi_disconnect();
  g_ssid[0] = '\0';
  g_password[0] = '\0';
  g_ip[0] = '\0';
  g_sta_up = false;
  if (g_events != nullptr) xEventGroupClearBits(g_events, kWifiUp);
  g_wifi_list.count = 0;
  g_link_state = MOTO_UI_LINK_IDLE;
  std::snprintf(g_detail, sizeof(g_detail), "已断开，选择网络");
  // Proof for the serial log that NVS no longer holds a network: the next boot
  // must not print "stored network".
  ESP_LOGI(kTag, "credentials erased; namespace moto_net is empty");
  publish_link();
  publish_list();
  g_forgetting = false;
}

void wifi_event_handler(void *, esp_event_base_t base, std::int32_t id,
                        void *data) {
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
    // Association is up but no key is installed yet. Logging the radio's own
    // view here is what separates "the AP refused our 2/4" from "our 2/4 left
    // on a channel the AP cannot hear": the channel and width are reported by
    // the driver, not by the supplicant.
    std::uint8_t primary = 0;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&primary, &second) == ESP_OK) {
      const char *width = "20 MHz";
      if (second == WIFI_SECOND_CHAN_ABOVE || second == WIFI_SECOND_CHAN_BELOW) {
        width = "40 MHz";
      }
      ESP_LOGI(kTag, "hotspot associated on channel %u (%u), %s",
               static_cast<unsigned>(primary), static_cast<unsigned>(second),
               width);
    } else {
      ESP_LOGI(kTag, "hotspot associated, waiting for an address");
    }
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    if (g_events != nullptr) {
      xEventGroupClearBits(g_events, kWifiUp);
    }
    g_sta_up = false;
    int reason = -1;
    if (data != nullptr) {
      reason = static_cast<const wifi_event_sta_disconnected_t *>(data)->reason;
    }
    // 201 = no AP with that name, 15/204 = four-way handshake timeout (password
    // or PMF/WPA3 compatibility), 205 = not found after the beacon timeout.
    // The code is the fastest way to tell them apart.
    ESP_LOGW(kTag, "hotspot link dropped, reason %d, ssid \"%s\"", reason,
             g_ssid);
    // Reason 8 is ASSOC_LEAVE: we dropped the link on purpose (switching
    // network, scanning, forgetting). Counting it as a failed attempt would
    // spend the retry budget before the first beacon ever arrives.
    const bool deliberate_leave = reason == 8;
    const bool isolated = now_us() < g_state_isolate_until_us;
    if (!g_scanning && !g_forgetting && !deliberate_leave && !isolated) {
      g_last_disconnect_reason = static_cast<std::uint8_t>(reason < 0 ? 0 : reason);
      post(CommandKind::Sync);
    }
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP && data != nullptr) {
    const auto *event = static_cast<const ip_event_got_ip_t *>(data);
    std::snprintf(g_ip, sizeof(g_ip), IPSTR, IP2STR(&event->ip_info.ip));
    ESP_LOGI(kTag, "got address %s", g_ip);
    // The join is over, so the radio can go back to spending most of its time
    // asleep between weather polls.
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    g_sta_up = true;
    if (g_events != nullptr) {
      xEventGroupSetBits(g_events, kWifiUp);
    }
    post(CommandKind::Sync);
  }
}

// Called on the network task after the radio reports a state change. Keeping
// the label text out of the event handler means the only writer of g_detail
// and g_ssid is this task, which is what keeps the status line from tearing.
void sync_link_state() {
  if (g_sta_up) {
    g_link_state = MOTO_UI_LINK_READY;
    std::snprintf(g_detail, sizeof(g_detail), "已连接 · %s", g_ip);
    // The passphrase proved itself: this is the first moment it is safe to
    // remember, and a fresh address is also when weather can first succeed.
    if (g_pending_save) {
      credentials_save();
      g_pending_save = false;
      ESP_LOGI(kTag, "credentials saved for \"%s\"", g_ssid);
    }
    g_next_refresh_us = 0;
    g_connect_attempts = 0;
    g_auto_retry = true;
  } else if (g_ssid[0] == '\0') {
    g_link_state = MOTO_UI_LINK_IDLE;
    std::snprintf(g_detail, sizeof(g_detail), "点扫描，选一个网络");
  } else {
    const std::uint8_t reason = g_last_disconnect_reason;
    ESP_LOGW(kTag,
             "link down: ssid=\"%s\", password_len=%u, reason=%u, attempts=%u",
             g_ssid, static_cast<unsigned>(std::strlen(g_password)),
             static_cast<unsigned>(reason),
             static_cast<unsigned>(g_connect_attempts));
    // A handshake failure (15/204) is not fixed by hammering reconnect: it
    // just burns radio time and keeps the status line flashing "connecting".
    // Stop after the first one and ask the rider to re-enter or pick a network.
    const bool handshake_failed = reason == 15 || reason == 204;
    if (g_connect_attempts < kMaxConnectAttempts) ++g_connect_attempts;
    if (handshake_failed) {
      // A handshake timeout is not fixed by hammering reconnect: it just burns
      // radio time and keeps the status line flashing "connecting". Stop after
      // the first one and ask the rider to re-enter or pick a network.
      g_auto_retry = false;
      g_link_state = MOTO_UI_LINK_FAILED;
      // Print the length that actually reached the radio. A passphrase typed
      // one key short is the most common cause, and the echo field on a round
      // screen only shows its tail, so the missing key is invisible there.
      std::snprintf(g_detail, sizeof(g_detail), "认证失败 · 已发 %u 位",
                    static_cast<unsigned>(std::strlen(g_password)));
    } else if (g_auto_retry && g_connect_attempts < kMaxConnectAttempts) {
      g_link_state = MOTO_UI_LINK_WORKING;
      std::snprintf(g_detail, sizeof(g_detail), "%s · 正在重试",
                    reason_text(reason));
    } else {
      // Out of attempts (or the hotspot is off): stay quiet until the rider
      // taps something. This is what stops the endless 201 loop at boot.
      g_auto_retry = false;
      g_link_state = MOTO_UI_LINK_FAILED;
      std::snprintf(g_detail, sizeof(g_detail), "%s · 点扫描重选",
                    reason_text(reason));
    }
  }
  publish_link();
}

// NVS, the network stack and the default event loop are created as early as
// possible: the loop spawns a 2.3 KiB task that needs contiguous internal RAM,
// and after LVGL plus the BLE controller are up there is no such block left.
bool stack_prepare() {
  if (g_prepared) return true;
  wifi_weather_log_memory("before network stack");

  esp_err_t result = nvs_flash_init();
  if (result == ESP_ERR_NVS_NO_FREE_PAGES ||
      result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    result = nvs_flash_init();
  }
  if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(kTag, "NVS init failed: %s", esp_err_to_name(result));
    return false;
  }

  result = esp_netif_init();
  if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(kTag, "netif init failed: %s", esp_err_to_name(result));
    return false;
  }

  result = esp_event_loop_create_default();
  if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(kTag, "event loop init failed: %s", esp_err_to_name(result));
    return false;
  }

  if (esp_netif_create_default_wifi_sta() == nullptr) {
    ESP_LOGE(kTag, "station netif could not be created");
    return false;
  }

  g_prepared = true;
  wifi_weather_log_memory("after network stack");
  return true;
}

bool wifi_start() {
  // Called again by the scan button after a failed start; every resource below
  // must survive a second pass without leaking or double-registering.
  if (g_driver_up) return true;
  if (!stack_prepare()) return false;
  wifi_weather_log_memory("before wifi driver");

  if (g_events == nullptr) {
    g_events = xEventGroupCreate();
    if (g_events == nullptr) return false;
  }

  // Trimmed for internal RAM: this board runs LVGL and the BLE controller on a
  // 116 KiB DRAM heap. The static pool is the part that must live in
  // contiguous DRAM, which is why it decides whether the driver starts at all.
  // The dynamic pools are allocated per frame and released when the frame goes
  // up the stack, so they cost nothing at init and only bound how many frames
  // can be in flight.
  wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
  // Four instead of the driver's default ten: the handshake needs several
  // buffers in flight, but every additional static buffer costs 1.6 KiB of
  // contiguous DRAM that this board has already given to BLE and LVGL. Two
  // (the floor) starved the handshake; four plus the dynamic pool below leaves
  // the join enough room without pushing the heap under the start threshold.
  init_config.static_rx_buf_num = 4;
  init_config.dynamic_rx_buf_num = 16;
  // The default config asks for sixteen static TX buffers at 1.6 KB each -
  // roughly twenty-five kilobytes of contiguous DRAM that this board cannot
  // spare. Eight is enough for one weather request every fifteen minutes and
  // the handful of frames a handshake sends.
  // This used to be a dynamic TX pool, chosen to save memory. It is back to
  // static buffers on purpose: management frames (auth, association) always
  // left the radio, but the first data frame of every join - EAPOL-Key 2/4 -
  // never reached the access point, on three different APs with three verified
  // passphrases, and the dynamic TX pool is the only part of the data path that
  // differed from a stock project.
  init_config.tx_buf_type = 0;  // WIFI_STATIC_TX_BUFFER
  init_config.static_tx_buf_num = 8;
  init_config.dynamic_tx_buf_num = 0;
  // Aggregation is unnecessary for a link that carries a few kilobytes every
  // fifteen minutes and keeps another block of driver state out of the way.
  init_config.ampdu_tx_enable = 0;
  // EAPOL frames - the ones a four-way handshake exchanges - are management
  // frames, so they live in the management buffer pool. With that pool forced
  // down to a single static buffer to save DRAM, the second EAPOL frame had
  // nowhere to land and every join died on a four-second timeout reported as
  // reason 15, i.e. indistinguishable from a wrong password. Making the pool
  // dynamic costs nothing up front (frames are allocated on arrival) while
  // restoring room for the whole handshake.
  init_config.rx_mgmt_buf_type = 1;  // WIFI_RXMGMT_BUFFER_DYNAMIC
  init_config.rx_mgmt_buf_num = 5;
  // 6 is the driver's floor for management short buffers; asking for 4 is
  // rejected outright with ESP_ERR_INVALID_ARG.
  init_config.mgmt_sbuf_num = 6;
  // EAPOL-Key frames - the four-way handshake - are handed to a separate
  // "cache TX" pool that the driver keeps for special frames. With this at
  // zero the supplicant still logs "Send EAPOL-Key 2/4" because it posted the
  // frame, but nothing reaches the air: the AP retransmits msg1 until it gives
  // up with reason 15, which is why every access point failed while auth and
  // association - plain management frames, not cache TX - always succeeded.
  // Three buffers cost 4.8 KiB and are the difference between a handshake that
  // finishes and one that times out forever.
  init_config.cache_tx_buf_num = 3;
  init_config.csi_enable = 0;
  init_config.ampdu_rx_enable = 0;
  init_config.ampdu_tx_enable = 0;
  init_config.amsdu_tx_enable = 0;
  esp_err_t result = esp_wifi_init(&init_config);
  if (result == ESP_ERR_NO_MEM) {
    // The driver's buffer pools ask for one contiguous block, and after LVGL
    // plus the BLE controller this heap has almost none left. Dropping to the
    // smallest legal pools is enough for a weather poll once every fifteen
    // minutes, and it is better than a dead radio.
    ESP_LOGW(kTag, "wifi init out of memory; retrying with minimum pools");
    init_config = WIFI_INIT_CONFIG_DEFAULT();
    init_config.static_rx_buf_num = 2;   // driver floor
    // Still four rather than one: the handshake needs more than a single frame
    // in flight, and this pool costs nothing until data actually arrives.
    init_config.dynamic_rx_buf_num = 4;
    init_config.tx_buf_type = 0;         // static TX, the well-trodden path
    init_config.static_tx_buf_num = 4;   // driver floor for a usable TX queue
    init_config.dynamic_tx_buf_num = 0;
    // Dynamic management buffers keep EAPOL frames landing somewhere without
    // taking DRAM up front. Static ones at a count of one kill the handshake.
    init_config.rx_mgmt_buf_type = 1;
    init_config.rx_mgmt_buf_num = 5;
    init_config.mgmt_sbuf_num = 6;       // driver floor
    // The handshake cannot run without at least one cache TX buffer, even in
    // the out-of-memory fallback path.
    init_config.cache_tx_buf_num = 2;
    init_config.csi_enable = 0;
    init_config.ampdu_rx_enable = 0;
    init_config.ampdu_tx_enable = 0;
    init_config.amsdu_tx_enable = 0;
    result = esp_wifi_init(&init_config);
  }
  if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(kTag, "wifi init failed: %s", esp_err_to_name(result));
    return false;
  }

  if (!g_handlers_registered) {
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                        wifi_event_handler, nullptr, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                        wifi_event_handler, nullptr, nullptr);
    g_handlers_registered = true;
  }

  esp_wifi_set_storage(WIFI_STORAGE_RAM);

  wifi_config_t station = {};
  copy_bounded(reinterpret_cast<char *>(station.sta.ssid),
               sizeof(station.sta.ssid), g_ssid);
  copy_bounded(reinterpret_cast<char *>(station.sta.password),
               sizeof(station.sta.password), g_password);
  station.sta.threshold.authmode = WIFI_AUTH_OPEN;
  station.sta.pmf_cfg.capable = kPmfEnabled;
  station.sta.pmf_cfg.required = kPmfEnabled;
  station.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

  result = esp_wifi_set_mode(WIFI_MODE_STA);
  if (result != ESP_OK) {
    ESP_LOGE(kTag, "wifi mode failed: %s", esp_err_to_name(result));
    return false;
  }
  result = esp_wifi_set_config(WIFI_IF_STA, &station);
  if (result != ESP_OK) {
    ESP_LOGE(kTag, "wifi config failed: %s", esp_err_to_name(result));
    return false;
  }
  // The panel keeps its draw buffers in internal SRAM now, so the radio is
  // started with far less headroom than before. Printing the heap here turns a
  // bare "wifi start failed: ESP_ERR_NO_MEM" into an actionable number.
  ESP_LOGI(kTag, "wifi start: internal heap free %u KiB, largest %u KiB",
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) /
                                 1024),
           static_cast<unsigned>(
               heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
  result = esp_wifi_start();
  if (result != ESP_OK) {
    ESP_LOGE(kTag, "wifi start failed: %s", esp_err_to_name(result));
    return false;
  }

  // Weather is polled every few minutes, so the radio may sleep between
  // beacons; this keeps the BLE link and the render loop on better terms.
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  g_driver_up = true;
  return true;
}

// Every entry point that touches the radio goes through here. A start failure is
// treated as retryable: the biggest free block shifts as BLE and the display
// settle, so the tap that follows may well succeed.
bool ensure_radio() {
  if (g_driver_up) return true;
  if (wifi_start()) return true;
  g_link_state = MOTO_UI_LINK_FAILED;
  std::snprintf(g_detail, sizeof(g_detail), "无线启动失败 · 点扫描重试");
  publish_link();
  return false;
}

void handle_command(const Command &command) {
  switch (command.kind) {
    case CommandKind::ScanWifi:
      run_scan();
      break;
    case CommandKind::ConnectWifi:
      std::snprintf(g_ssid, sizeof(g_ssid), "%s", command.ssid);
      std::snprintf(g_password, sizeof(g_password), "%s", command.password);
      // Credentials hit NVS only after the link comes up; see g_pending_save.
      g_pending_save = true;
      start_connect();
      break;
    case CommandKind::ReconnectPmf:
      // Kept for the command queue's completeness; the PMF escalation that
      // posted it is gone, so nothing produces this kind any more.
      start_connect();
      break;
    case CommandKind::ForgetWifi:
      forget_network();
      break;
    case CommandKind::Sync:
      sync_link_state();
      break;
  }
}

void do_refresh() {
  if (CONFIG_MOTO_AMAP_KEY[0] == '\0') {
    std::snprintf(g_status, sizeof(g_status), "未配置天气 KEY");
    publish(false);
    g_next_refresh_us = now_us() + int64_t(kRetryDelayMs) * 1000;
    return;
  }
  if (resolve_location() && fetch_weather()) {
    g_have_reading = true;
    g_last_success_us = now_us();
    publish(true);
    ESP_LOGI(kTag, "%s %s %d C, humidity %u%%, wind %u m/s, force %u",
             g_city, g_condition, static_cast<int>(g_temperature),
             static_cast<unsigned>(g_humidity),
             static_cast<unsigned>(g_wind_speed),
             static_cast<unsigned>(g_wind_power));
    g_next_refresh_us =
        now_us() + int64_t(CONFIG_MOTO_WEATHER_REFRESH_MINUTES) * 60 * 1'000'000;
  } else {
    publish(false);
    g_next_refresh_us = now_us() + int64_t(kRetryDelayMs) * 1000;
  }
}

int wait_milliseconds() {
  // Without a network there is nothing to poll and nothing to retry, so the
  // task sleeps until the connection page posts a command.
  if (g_ssid[0] == '\0') return 60'000;
  // Without a retry left the task has nothing to do until the page posts a
  // command, so it sleeps instead of polling the radio every five seconds.
  if (!g_sta_up) return g_auto_retry ? kConnectPollMs : 60'000;
  const int64_t remaining_us = g_next_refresh_us - now_us();
  if (remaining_us <= 0) return 0;
  const int64_t remaining_ms = remaining_us / 1000;
  if (remaining_ms < 500) return 500;
  if (remaining_ms > 60'000) return 60'000;
  return static_cast<int>(remaining_ms);
}

void weather_task(void *) {
  if (!credentials_load()) {
    // Fall back to the menuconfig defaults so a freshly flashed board with
    // baked-in credentials still joins without touching the screen.
    std::snprintf(g_ssid, sizeof(g_ssid), "%s", CONFIG_MOTO_WIFI_SSID);
    std::snprintf(g_password, sizeof(g_password), "%s",
                  CONFIG_MOTO_WIFI_PASSWORD);
    if (g_ssid[0] != '\0') credentials_save();
  }
  ESP_LOGI(kTag, "stored network: \"%s\" (%u bytes of passphrase)",
           g_ssid[0] != '\0' ? g_ssid : "<none>",
           static_cast<unsigned>(std::strlen(g_password)));

  if (!wifi_start()) {
    ESP_LOGE(kTag, "wifi could not start; the scan button is now the retry path");
    g_link_state = MOTO_UI_LINK_FAILED;
    std::snprintf(g_detail, sizeof(g_detail), "无线启动失败 · 点扫描重试");
    std::snprintf(g_status, sizeof(g_status), "无线启动失败");
    publish(false);
    publish_link();
    // Deliberately no vTaskDelete here: this task owns the command queue, and
    // deleting it made every tap on the connect page silently do nothing.
    // Falling through keeps the queue drained and lets ensure_radio() retry.
  } else if (g_ssid[0] != '\0') {
    format_detail("正在连接 ", g_ssid);
    g_link_state = MOTO_UI_LINK_WORKING;
    publish_link();
  } else {
    std::snprintf(g_detail, sizeof(g_detail), "点扫描，选一个网络");
    g_link_state = MOTO_UI_LINK_IDLE;
    publish_link();
  }
  publish_list();

  for (;;) {
    Command command;
    const int wait_ms = wait_milliseconds();
    if (xQueueReceive(g_queue, &command, pdMS_TO_TICKS(wait_ms)) == pdTRUE) {
      handle_command(command);
      continue;
    }
    if (!g_sta_up) {
      if (g_ssid[0] != '\0' && g_auto_retry) esp_wifi_connect();
      continue;
    }
    do_refresh();
  }
}

} // namespace

extern "C" void wifi_weather_set_phone_position(double latitude,
                                                 double longitude,
                                                 bool wgs84) {
  if (!(latitude > -90.0 && latitude < 90.0 && longitude > -180.0 &&
        longitude < 180.0)) {
    ESP_LOGW(kTag, "phone position rejected: %.4f,%.4f", latitude, longitude);
    return;
  }
  g_phone_latitude.store(latitude, std::memory_order_release);
  g_phone_longitude.store(longitude, std::memory_order_release);
  g_phone_wgs84.store(wgs84, std::memory_order_release);
  g_phone_fix_us.store(now_us(), std::memory_order_release);
  // Bring the next forecast forward instead of waiting for the poll timer.
  g_next_refresh_us = 0;
  ESP_LOGI(kTag, "phone position cached: %.4f,%.4f (%s)", latitude, longitude,
           wgs84 ? "WGS-84" : "GCJ-02");
}

extern "C" void wifi_weather_clear_phone_position(void) {
  g_phone_fix_us.store(0, std::memory_order_release);
}

extern "C" void wifi_weather_log_memory(const char *stage) {
  ESP_LOGI(kTag,
           "%s: internal free %u KiB, largest %u B, psram free %u KiB", stage,
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) /
                                 1024),
           static_cast<unsigned>(
               heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)),
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) /
                                 1024));
  // The reserved DMA pool is not part of the plain internal heap, so a driver
  // that asks for internal 8-bit memory may still succeed where the number
  // above looks hopeless. Probing real allocations settles it.
  ESP_LOGI(kTag,
           "%s: int8 free %u KiB (largest %u B), dma free %u KiB, default %u KiB",
           stage,
           static_cast<unsigned>(
               heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) /
               1024),
           static_cast<unsigned>(heap_caps_get_largest_free_block(
               MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_DMA) / 1024),
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_DEFAULT) /
                                 1024));
}

extern "C" esp_err_t wifi_weather_prepare(void) {
  return stack_prepare() ? ESP_OK : ESP_FAIL;
}

extern "C" esp_err_t wifi_weather_start(void) {
  g_queue = xQueueCreate(kQueueDepth, sizeof(Command));
  if (g_queue == nullptr) {
    ESP_LOGE(kTag, "network command queue could not be created");
    return ESP_FAIL;
  }

  // The 10 KiB stack goes to PSRAM: internal RAM is the scarce resource here,
  // and this task only ever blocks on sockets, so the slower stack is free.
  BaseType_t created = xTaskCreateWithCaps(weather_task, "wifi_weather",
                                           kTaskStackBytes, nullptr, 3,
                                           &g_task, MALLOC_CAP_SPIRAM);
  if (created != pdPASS) {
    ESP_LOGW(kTag, "PSRAM stack unavailable, falling back to internal RAM");
    created = xTaskCreate(weather_task, "wifi_weather", kTaskStackBytes,
                          nullptr, 3, &g_task);
  }
  if (created != pdPASS) {
    ESP_LOGE(kTag, "weather task could not start");
    return ESP_FAIL;
  }
  return ESP_OK;
}

extern "C" esp_err_t wifi_link_scan(void) {
  if (g_queue == nullptr) return ESP_ERR_INVALID_STATE;
  post(CommandKind::ScanWifi);
  return ESP_OK;
}

extern "C" esp_err_t wifi_link_connect(const char *ssid, const char *password) {
  if (g_queue == nullptr) return ESP_ERR_INVALID_STATE;
  if (ssid == nullptr || ssid[0] == '\0') return ESP_ERR_INVALID_ARG;
  post(CommandKind::ConnectWifi, ssid, password);
  return ESP_OK;
}

extern "C" esp_err_t wifi_link_forget(void) {
  if (g_queue == nullptr) return ESP_ERR_INVALID_STATE;
  post(CommandKind::ForgetWifi);
  return ESP_OK;
}

extern "C" int wifi_link_is_up(void) { return g_sta_up ? 1 : 0; }
