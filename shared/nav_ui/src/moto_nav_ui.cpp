#include "moto_nav_ui.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <type_traits>

#include "lvgl.h"

#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#endif

// Source Han Sans SC subsets. The 16 px face carries the whole GB2312 plane so
// any city name the weather service returns can be rendered; the 20 px and
// 28 px faces only need the small controlled vocabularies listed in
// scripts/generate_fonts.sh.
LV_FONT_DECLARE(moto_font_cn_16);
LV_FONT_DECLARE(moto_font_cn_28);

namespace {

constexpr lv_color_t kBlack = LV_COLOR_MAKE(0x05, 0x06, 0x07);
constexpr lv_color_t kWhite = LV_COLOR_MAKE(0xF3, 0xF4, 0xEF);
constexpr lv_color_t kIce = LV_COLOR_MAKE(0xB8, 0xED, 0xF5);
constexpr lv_color_t kGraphite = LV_COLOR_MAKE(0x30, 0x35, 0x39);
// Real surrounding roads need to remain legible on the AMOLED's true-black
// background.  LV_OPA_70 is 70/255 (not 70 percent), which made the previous
// road layer effectively disappear on the physical display.
constexpr lv_color_t kRoadGray = LV_COLOR_MAKE(0x42, 0x47, 0x4B);
constexpr lv_color_t kRoadMajor = LV_COLOR_MAKE(0x62, 0x69, 0x6D);
constexpr lv_color_t kRoadMinor = LV_COLOR_MAKE(0x2B, 0x30, 0x33);
constexpr lv_color_t kBuildingGray = LV_COLOR_MAKE(0x24, 0x29, 0x2C);
constexpr lv_color_t kBuildingLandmark = LV_COLOR_MAKE(0x38, 0x40, 0x44);
constexpr lv_color_t kQuiet = LV_COLOR_MAKE(0x78, 0x7E, 0x7F);
constexpr lv_color_t kSoft = LV_COLOR_MAKE(0xAE, 0xB2, 0xB0);
constexpr lv_color_t kAmber = LV_COLOR_MAKE(0xE6, 0xC8, 0x4F);
constexpr lv_color_t kRed = LV_COLOR_MAKE(0xFF, 0x4B, 0x43);
// Today's low and high on the weather page. Brighter than the ring bands so
// they stay legible as text, but the same hue family, so the colour still says
// "cold" and "warm" without a legend.
constexpr lv_color_t kColdRead = LV_COLOR_MAKE(0x4E, 0x8F, 0xE0);
constexpr lv_color_t kHotRead = LV_COLOR_MAKE(0xE0, 0x8A, 0x3C);
constexpr lv_color_t kGreen = LV_COLOR_MAKE(0x69, 0xD4, 0x94);
constexpr double kPi = 3.14159265358979323846;
constexpr int kCompassTickCount = 24;
constexpr int kDesignWidth = 360;
constexpr std::uint32_t kPageDotsVisibleMs = 5'000;
// Keep LVGL, the UI interpolation timer and IMU presentation on the same
// 40 Hz cadence. The previous 40/33 ms mismatch periodically produced a
// 66 ms visual gap even when both tasks were otherwise keeping up.
constexpr std::uint32_t kRouteMotionFrameMs = 25;
static_assert(LV_DEF_REFR_PERIOD == kRouteMotionFrameMs,
              "LVGL refresh and map motion must use the same cadence");
constexpr std::uint32_t kConnectionSuccessHoldMs = 920;

enum class LifecycleVisual : std::uint8_t {
    Hidden = 0,
    PhoneOffline,
    PhoneConnecting,
    Connected,
    Ready,
    Planning,
};

constexpr int px(int value) {
    return value >= 0
               ? (value * MOTO_UI_CANVAS_WIDTH + kDesignWidth / 2) /
                     kDesignWidth
               : -((-value * MOTO_UI_CANVAS_WIDTH + kDesignWidth / 2) /
                   kDesignWidth);
}

constexpr double px(double value) {
    return value * static_cast<double>(MOTO_UI_CANVAS_WIDTH) /
           static_cast<double>(kDesignWidth);
}

// Geometry of the weather dial, in the 360-unit design space that px() scales
// to the 466 px panel. Modelled on a mechanical thermo-hygrometer: the outer
// ring is temperature over -30..60 C, the inner lower ring is humidity over
// 0..100 %, and both carry a colour band for cold / comfortable / hot.
constexpr int kWeatherCenterX = 180;
constexpr int kWeatherTempRadius = 144;
constexpr int kWeatherTempWidth = 11;
constexpr int kWeatherHumCenterY = 235;
constexpr int kWeatherHumRadius = 60;
constexpr int kWeatherHumWidth = 8;
constexpr int kWeatherTempMinC = -30;
constexpr int kWeatherTempMaxC = 60;
// LVGL arc angles run clockwise from 3 o'clock. Temperature sweeps 150 -> 30
// (240 deg through 12 o'clock), humidity 10 -> 170 (160 deg through 6 o'clock).
constexpr double kWeatherTempStartDeg = 150.0;
constexpr double kWeatherTempSpanDeg = 240.0;
constexpr double kWeatherHumStartDeg = 170.0;
constexpr double kWeatherHumSpanDeg = 160.0;

double weather_temp_angle(int celsius) {
    if(celsius < kWeatherTempMinC) celsius = kWeatherTempMinC;
    if(celsius > kWeatherTempMaxC) celsius = kWeatherTempMaxC;
    const double fraction = static_cast<double>(celsius - kWeatherTempMinC) /
                            static_cast<double>(kWeatherTempMaxC -
                                                kWeatherTempMinC);
    return kWeatherTempStartDeg + fraction * kWeatherTempSpanDeg;
}

double weather_humidity_angle(int percent) {
    if(percent < 0) percent = 0;
    if(percent > 100) percent = 100;
    return kWeatherHumStartDeg -
           static_cast<double>(percent) * kWeatherHumSpanDeg / 100.0;
}

// Puts a marker on a ring. The marker is centred on the point, so half its
// size is subtracted instead of relying on the label's own alignment.
void place_weather_marker(lv_obj_t *marker, int center_y, int radius,
                          double angle_deg) {
    if(marker == nullptr) return;
    const double rad = angle_deg * kPi / 180.0;
    const double x = static_cast<double>(kWeatherCenterX) +
                     static_cast<double>(radius) * std::cos(rad);
    const double y = static_cast<double>(center_y) +
                     static_cast<double>(radius) * std::sin(rad);
    const int half = px(9) / 2;
    lv_obj_set_pos(marker, static_cast<int>(px(x)) - half,
                   static_cast<int>(px(y)) - half);
}

lv_obj_t *create_weather_marker(lv_obj_t *page, lv_color_t color) {
    lv_obj_t *marker = lv_obj_create(page);
    lv_obj_remove_style_all(marker);
    lv_obj_clear_flag(marker, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(marker, px(9), px(9));
    lv_obj_set_style_radius(marker, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(marker, color, 0);
    lv_obj_set_style_bg_opa(marker, LV_OPA_COVER, 0);
    return marker;
}

struct MapPolyline {
    const lv_point_precise_t *points = nullptr;
    std::uint16_t count = 0;
};

// The on-device passphrase keyboard funnels every key through one handler, so
// the layout is plain data: a character to insert or a command to run.
enum : std::uint8_t {
    kKeyInsert = 0,
    kKeyCancel,
    kKeyMode,
    kKeyShift,
    kKeySpace,
    kKeyBackspace,
    kKeyClear,
    kKeySubmit,
};

struct ConnectKey {
    lv_obj_t *button = nullptr;
    lv_obj_t *label = nullptr;
    // Single ASCII character, or null for a command key. Mutable so a Shift
    // tap can rewrite the key's own buffer in place.
    char *text = nullptr;
    std::uint8_t action = kKeyInsert;
};

constexpr int kKeyColumns = 10;
constexpr int kKeyRows = 3;
// Three letter rows plus six command keys (the extra one is Shift/symbol page).
constexpr int kKeysPerPanel = kKeyColumns * kKeyRows + 6;
// Layouts live at file scope so a Shift tap can re-letter the already-created
// key objects in place. Switching case or symbol page never builds a widget.
constexpr const char *kAlphaRows[kKeyRows] = {
    "qwertyuiop",
    "asdfghjkl_",
    "zxcvbnm-.@",
};
// Every printable ASCII character legal in a WPA passphrase is reachable:
// set A keeps the common ones, set B adds quotes, brackets, braces, angles,
// backslash, caret and backtick that used to be impossible to type.
constexpr const char *kSymbolRowsA[kKeyRows] = {
    "1234567890",
    "-_.@#$%&*+",
    "!?/:;,=~()",
};
constexpr const char *kSymbolRowsB[kKeyRows] = {
    "1234567890",
    "\"'[]{}<>|^",
    "\\`/?:;=+-_",
};
// A WiFi scan can return more rows than a BLE scan; two slots are reserved on
// each tab: the rescan entry and the "forget / disconnect" action.
constexpr int kConnectRowCapacity = MOTO_UI_WIFI_LIST_CAPACITY + 2;
constexpr int kConnectRowHeight = 40;
constexpr int kConnectRowGap = 4;

// Only the link state is kept here; the accompanying sentences live in UI-owned
// buffers so a caller's stack string is never referenced after it returns.
struct ConnectState {
    moto_ui_link_state_t wifi_state = MOTO_UI_LINK_IDLE;
    moto_ui_link_state_t ble_state = MOTO_UI_LINK_IDLE;
};

struct Ui {
    lv_obj_t *screen = nullptr;
    lv_obj_t *pages[MOTO_UI_PAGE_COUNT]{};
    lv_obj_t *page_dots[MOTO_UI_PAGE_COUNT]{};
    lv_timer_t *page_dots_timer = nullptr;
    moto_ui_page_t page = MOTO_UI_PAGE_NAVIGATION;
    bool page_dots_visible = true;

    lv_obj_t *nav_map = nullptr;
    lv_obj_t *nav_buildings[MOTO_UI_BUILDING_FOOTPRINT_CAPACITY]{};
    MapPolyline nav_building_lines[MOTO_UI_BUILDING_FOOTPRINT_CAPACITY]{};
    lv_point_precise_t nav_building_points[
        MOTO_UI_BUILDING_POINT_CAPACITY +
        MOTO_UI_BUILDING_FOOTPRINT_CAPACITY]{};
    float nav_building_x[MOTO_UI_BUILDING_POINT_CAPACITY]{};
    float nav_building_y[MOTO_UI_BUILDING_POINT_CAPACITY]{};
    float nav_building_target_x[MOTO_UI_BUILDING_POINT_CAPACITY]{};
    float nav_building_target_y[MOTO_UI_BUILDING_POINT_CAPACITY]{};
    moto_ui_building_span_t
        nav_building_spans[MOTO_UI_BUILDING_FOOTPRINT_CAPACITY]{};
    std::uint8_t nav_building_point_count = 0;
    std::uint8_t nav_building_footprint_count = 0;
    std::uint32_t nav_building_scene_revision = 0;
    lv_obj_t *nav_roads[MOTO_UI_ROAD_POLYLINE_CAPACITY]{};
    MapPolyline nav_road_lines[MOTO_UI_ROAD_POLYLINE_CAPACITY]{};
    lv_point_precise_t nav_road_points[MOTO_UI_ROAD_POINT_CAPACITY]{};
    float nav_road_x[MOTO_UI_ROAD_POINT_CAPACITY]{};
    float nav_road_y[MOTO_UI_ROAD_POINT_CAPACITY]{};
    float nav_road_target_x[MOTO_UI_ROAD_POINT_CAPACITY]{};
    float nav_road_target_y[MOTO_UI_ROAD_POINT_CAPACITY]{};
    moto_ui_polyline_span_t
        nav_road_spans[MOTO_UI_ROAD_POLYLINE_CAPACITY]{};
    std::uint8_t nav_road_point_count = 0;
    std::uint8_t nav_road_polyline_count = 0;
    std::uint32_t nav_road_scene_revision = 0;
    lv_obj_t *nav_route_shadow = nullptr;
    lv_obj_t *nav_route = nullptr;
    MapPolyline nav_route_shadow_line{};
    MapPolyline nav_route_line{};
    lv_point_precise_t nav_route_points[MOTO_UI_ROUTE_POINT_CAPACITY]{};
    float nav_route_x[MOTO_UI_ROUTE_POINT_CAPACITY]{};
    float nav_route_y[MOTO_UI_ROUTE_POINT_CAPACITY]{};
    float nav_route_target_x[MOTO_UI_ROUTE_POINT_CAPACITY]{};
    float nav_route_target_y[MOTO_UI_ROUTE_POINT_CAPACITY]{};
    std::uint8_t nav_route_point_count = 0;
    std::uint8_t nav_route_target_count = 0;
    std::uint32_t nav_route_identity = 0;
    std::uint32_t nav_route_generation = 0;
    lv_timer_t *nav_route_motion_timer = nullptr;
    lv_obj_t *nav_marker = nullptr;
    lv_obj_t *nav_status = nullptr;
    lv_obj_t *nav_distance = nullptr;
    lv_obj_t *nav_unit = nullptr;
    lv_obj_t *nav_maneuver = nullptr;
    moto_maneuver_t nav_maneuver_type = MOTO_MANEUVER_STRAIGHT;
    lv_obj_t *nav_limit = nullptr;
    lv_obj_t *nav_limit_value = nullptr;
    lv_obj_t *nav_progress = nullptr;

    // A full-screen empty-state surface replaces the old tiny
    // WAITING FOR PHONE / WAITING FOR ROUTE caption. It is kept inside the
    // navigation page so the speed and compass tools remain independently
    // usable while the phone is disconnected.
    lv_obj_t *nav_lifecycle = nullptr;
    lv_obj_t *nav_lifecycle_symbol = nullptr;
    lv_obj_t *nav_lifecycle_title = nullptr;
    lv_obj_t *nav_lifecycle_subtitle = nullptr;
    lv_obj_t *nav_lifecycle_kicker = nullptr;
    lv_timer_t *nav_lifecycle_timer = nullptr;
    lv_timer_t *nav_success_timer = nullptr;
    moto_ui_phone_connection_t phone_connection = MOTO_UI_PHONE_OFFLINE;
    LifecycleVisual lifecycle_visual = LifecycleVisual::Hidden;
    LifecycleVisual lifecycle_target = LifecycleVisual::Hidden;
    std::uint16_t lifecycle_phase_deg = 0;
    bool lifecycle_success_active = false;
    bool navigation_has_guidance = false;
    bool navigation_route_request_in_flight = false;

    // Weather is device-sourced (wifi_weather), not phone-sourced: the round
    // screen has no weather sensor and no GNSS, and the city comes from the
    // access network's egress IP. Every label starts in the "--" waiting
    // layout so a swipe never lands on a fabricated reading.
    //
    // The page is a twin-ring dial modelled on a mechanical thermo-hygrometer:
    // the outer ring is temperature, the inner lower ring is humidity, and the
    // colour bands mark cold / comfortable / hot. The rings never change; only
    // the two markers move, so a reading update touches four objects.
    lv_obj_t *weather_city = nullptr;
    lv_obj_t *weather_condition = nullptr;
    lv_obj_t *weather_wind = nullptr;
    lv_obj_t *weather_temperature = nullptr;
    lv_obj_t *weather_temp_max = nullptr;
    lv_obj_t *weather_temp_min = nullptr;
    lv_obj_t *weather_humidity = nullptr;
    lv_obj_t *weather_temp_marker = nullptr;
    lv_obj_t *weather_humidity_marker = nullptr;
    lv_obj_t *weather_status = nullptr;

    // The compass dial is one bitmap refreshed on a 50 ms timer. Seventy-two
    // tick lines as separate objects meant seventy-two dirty regions per frame
    // and the page felt sticky while panning; a single canvas is one region.
    lv_obj_t *compass_canvas = nullptr;
    lv_timer_t *compass_timer = nullptr;
    lv_obj_t *compass_heading = nullptr;
    lv_obj_t *compass_speed = nullptr;
    // The speed keeps the heading's 48 px digits; only the unit is set at half
    // that size, so the two are separate labels pinned either side of centre.
    lv_obj_t *compass_speed_unit = nullptr;

    lv_obj_t *music_source = nullptr;
    lv_obj_t *music_title = nullptr;
    lv_obj_t *music_artist = nullptr;
    lv_obj_t *music_disc = nullptr;
    lv_obj_t *music_buttons[4]{};
    lv_obj_t *music_button_labels[4]{};
    moto_music_state_t music{};
    char music_source_text[32]{};
    char music_title_text[64]{};
    char music_artist_text[48]{};

    // The fourth page hosts the altitude instrument when the phone sends
    // AltitudeState. The music widgets stay in the tree and are hidden instead
    // of destroyed so both views can swap at runtime without rebuilding LVGL
    // objects on the render task.
    lv_obj_t *altitude_group = nullptr;
    lv_obj_t *altitude_value = nullptr;
    lv_obj_t *altitude_totals = nullptr;
    bool altitude_mode = false;
    bool altitude_page_enabled = false;

    moto_music_command_callback_t music_callback = nullptr;
    void *music_callback_context = nullptr;

    // ---- page 5: on-device connection setup -------------------------------
    // The page owns no radio logic. It renders whatever the ESP32 network
    // module reports and forwards taps through one callback, which keeps the
    // LVGL task free of blocking scans.
    lv_obj_t *connect_status = nullptr;
    lv_obj_t *connect_tabs[2]{};
    lv_obj_t *connect_tab_labels[2]{};
    lv_obj_t *connect_list = nullptr;
    lv_obj_t *connect_rows[kConnectRowCapacity]{};
    lv_obj_t *connect_row_title[kConnectRowCapacity]{};
    lv_obj_t *connect_row_meta[kConnectRowCapacity]{};
    // Stable copies of the row strings: the list points at these buffers so a
    // scan result never leaves a label referencing a freed caller buffer.
    char connect_row_title_text[kConnectRowCapacity][40]{};
    char connect_row_meta_text[kConnectRowCapacity][16]{};
    // What each visible row means right now. Storing it beats re-deriving it
    // from the list lengths, which shift between the tap and the handler.
    std::uint8_t connect_row_action[kConnectRowCapacity]{};
    std::uint8_t connect_row_index[kConnectRowCapacity]{};
    char key_text[kKeysPerPanel * 2][2]{};
    std::uint8_t connect_row_count = 0;
    std::uint8_t connect_tab = 0;
    moto_ui_wifi_list_t wifi_list{};
    moto_ui_ble_list_t ble_list{};
    ConnectState connect_state{};
    char connect_ssid_text[40]{};
    // Holds the full handshake-failure line from the network task.
    char connect_wifi_detail[64]{};
    char connect_ble_name[24]{};
    char connect_ble_detail[40]{};
    moto_connect_callback_t connect_callback = nullptr;
    void *connect_callback_context = nullptr;

    // Passphrase overlay. Two panels (letters and digits) are built once and
    // toggled, so switching modes never allocates on the render task.
    lv_obj_t *keyboard = nullptr;
    lv_obj_t *keyboard_ssid = nullptr;
    lv_obj_t *keyboard_value = nullptr;
    // The caption doubles as a live character counter: a passphrase typed one
    // key short still looks fine in the echo field, and the radio only reports
    // it minutes later as "authentication failed".
    lv_obj_t *keyboard_caption = nullptr;
    char keyboard_caption_text[40]{};
    lv_obj_t *keyboard_panel[2]{};
    ConnectKey keys[kKeysPerPanel * 2]{};
    // First insert-key index of each panel and the Shift key of each panel,
    // recorded at build time so the in-place re-lettering needs no search.
    std::uint8_t panel_key_base[2]{};
    std::uint8_t shift_key_index[2]{};
    std::uint8_t key_count = 0;
    // 0 = alpha lower, 1 = alpha upper, 2 = symbols A, 3 = symbols B.
    std::uint8_t keyboard_mode = 0;
    char passphrase[MOTO_UI_PASSPHRASE_CAPACITY]{};
    char pending_ssid[MOTO_UI_WIFI_SSID_CAPACITY]{};

    moto_page_change_callback_t page_callback = nullptr;
    void *page_callback_context = nullptr;
    moto_demo_change_callback_t demo_callback = nullptr;
    void *demo_callback_context = nullptr;
    bool music_page_enabled = true;
    bool demo_active = false;
    bool reduce_motion = false;
};

#if defined(ESP_PLATFORM)
// Every widget handle for every page hangs off this struct, but only the LVGL
// task ever touches it. Internal RAM on this board belongs to the BLE
// controller and the WiFi driver, so the instance lives in PSRAM and the
// internal allocation stays only as a fallback.
void *allocate_ui_storage() {
    void *storage = heap_caps_malloc(sizeof(Ui),
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (storage == nullptr) {
        storage = heap_caps_malloc(sizeof(Ui), MALLOC_CAP_8BIT);
    }
    return storage;
}

Ui &ui = *new (allocate_ui_storage()) Ui{};
#else
Ui ui;
#endif

void reset_ui_state() {
    static_assert(std::is_trivially_copyable_v<Ui>,
                  "Ui must remain safe to reset without a stack temporary");

    // `ui = {}` materializes the complete aggregate as a temporary.  The
    // offline map buffers make Ui about 15 KiB, so that temporary can consume
    // nearly the whole ESP-IDF main-task stack before LVGL is called.  Clear
    // the retained instance in place and restore the two non-zero defaults.
    std::memset(&ui, 0, sizeof(ui));
    ui.page = MOTO_UI_PAGE_NAVIGATION;
    ui.page_dots_visible = true;
    ui.nav_maneuver_type = MOTO_MANEUVER_STRAIGHT;
    ui.phone_connection = MOTO_UI_PHONE_OFFLINE;
    ui.lifecycle_visual = LifecycleVisual::Hidden;
    ui.lifecycle_target = LifecycleVisual::Hidden;
    ui.music_page_enabled = true;
    ui.altitude_page_enabled = false;
    ui.altitude_mode = false;
    // Force the first geometry payload to bind every mutable LVGL line even
    // when its protocol revision happens to start at zero.
    ui.nav_route_generation = ~std::uint32_t{0};
    ui.nav_route_identity = ~std::uint32_t{0};
    ui.nav_road_scene_revision = ~std::uint32_t{0};
    ui.nav_building_scene_revision = ~std::uint32_t{0};
}

lv_obj_t *make_layer(lv_obj_t *parent) {
    lv_obj_t *layer = lv_obj_create(parent);
    lv_obj_remove_style_all(layer);
    lv_obj_set_size(layer, MOTO_UI_CANVAS_WIDTH, MOTO_UI_CANVAS_HEIGHT);
    lv_obj_set_pos(layer, 0, 0);
    lv_obj_remove_flag(layer, LV_OBJ_FLAG_SCROLLABLE);
    return layer;
}

lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font,
                     lv_color_t color, const char *text) {
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, color, 0);
    lv_label_set_text(label, text);
    return label;
}

void copy_text(char *destination, std::size_t capacity, const char *source,
               const char *fallback) {
    if(capacity == 0) return;
    const char *value = source != nullptr && source[0] != '\0' ? source : fallback;
    std::snprintf(destination, capacity, "%s", value != nullptr ? value : "");
}

lv_color_t traffic_color(moto_traffic_t traffic) {
    switch(traffic) {
        case MOTO_TRAFFIC_CLEAR: return kIce;
        case MOTO_TRAFFIC_SLOW: return kAmber;
        case MOTO_TRAFFIC_CONGESTED:
        case MOTO_TRAFFIC_SEVERE: return kRed;
        default: return kQuiet;
    }
}

const char *cardinal_name(std::uint16_t heading) {
    static const char *names[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    return names[((heading + 22U) / 45U) % 8U];
}

void draw_vehicle_marker(lv_event_t *event) {
    lv_obj_t *object = lv_event_get_target_obj(event);
    lv_area_t area;
    lv_obj_get_coords(object, &area);
    lv_layer_t *layer = lv_event_get_layer(event);

    lv_draw_triangle_dsc_t triangle;
    lv_draw_triangle_dsc_init(&triangle);
    triangle.color = kBlack;
    triangle.opa = LV_OPA_COVER;
    triangle.p[0] = {static_cast<lv_value_precise_t>(area.x1 + px(17)),
                     static_cast<lv_value_precise_t>(area.y1)};
    triangle.p[1] = {static_cast<lv_value_precise_t>(area.x1),
                     static_cast<lv_value_precise_t>(area.y1 + px(36))};
    triangle.p[2] = {static_cast<lv_value_precise_t>(area.x1 + px(34)),
                     static_cast<lv_value_precise_t>(area.y1 + px(36))};
    lv_draw_triangle(layer, &triangle);

    triangle.color = kWhite;
    triangle.p[0] = {static_cast<lv_value_precise_t>(area.x1 + px(17)),
                     static_cast<lv_value_precise_t>(area.y1 + px(5))};
    triangle.p[1] = {static_cast<lv_value_precise_t>(area.x1 + px(6)),
                     static_cast<lv_value_precise_t>(area.y1 + px(30))};
    triangle.p[2] = {static_cast<lv_value_precise_t>(area.x1 + px(28)),
                     static_cast<lv_value_precise_t>(area.y1 + px(30))};
    lv_draw_triangle(layer, &triangle);
}

bool page_available(moto_ui_page_t page) {
    if(page == MOTO_UI_PAGE_MUSIC) {
        return ui.music_page_enabled || ui.altitude_page_enabled;
    }
    return page >= MOTO_UI_PAGE_NAVIGATION && page < MOTO_UI_PAGE_COUNT;
}

void update_page_dots() {
    // Only pages the rider can actually reach get a dot, and the row is centred
    // from that count: the music slot is hidden unless it has data, and a gap
    // in the middle of the indicator reads as a broken page.
    constexpr int kDotStep = 22;
    int available = 0;
    for(int i = 0; i < MOTO_UI_PAGE_COUNT; ++i) {
        if(page_available(static_cast<moto_ui_page_t>(i))) ++available;
    }
    // Centre on the widest case (the active dot) so the row does not jump when
    // the selection moves.
    const int total = available > 0 ? (available - 1) * kDotStep + 16 : 0;
    const int left = (360 - total) / 2;
    int slot = 0;
    for(int i = 0; i < MOTO_UI_PAGE_COUNT; ++i) {
        const bool present = page_available(static_cast<moto_ui_page_t>(i));
        const bool active = present && i == static_cast<int>(ui.page);
        lv_obj_set_size(ui.page_dots[i], px(active ? 16 : 5), px(5));
        lv_obj_set_style_radius(ui.page_dots[i], px(3), 0);
        lv_obj_set_style_bg_color(ui.page_dots[i], active ? kWhite : kGraphite, 0);
        if(!present) {
            lv_obj_add_flag(ui.page_dots[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_set_x(ui.page_dots[i], px(left + slot * kDotStep));
        ++slot;
        if(ui.page_dots_visible) {
            lv_obj_remove_flag(ui.page_dots[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(ui.page_dots[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

void hide_page_dots(lv_timer_t *) {
    ui.page_dots_visible = false;
    update_page_dots();
    if(ui.page_dots_timer != nullptr) lv_timer_pause(ui.page_dots_timer);
}

void reveal_page_dots() {
    if(ui.screen == nullptr || ui.page_dots[0] == nullptr) return;
    ui.page_dots_visible = true;
    update_page_dots();
    if(ui.page_dots_timer != nullptr) {
        lv_timer_set_period(ui.page_dots_timer, kPageDotsVisibleMs);
        lv_timer_reset(ui.page_dots_timer);
        lv_timer_resume(ui.page_dots_timer);
    }
}

void interaction_event(lv_event_t *) {
    // While the passphrase keyboard covers the page its keys must not wake the
    // page indicator, which would otherwise be drawn on top of them.
    if(ui.keyboard != nullptr &&
       !lv_obj_has_flag(ui.keyboard, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    reveal_page_dots();
}

void install_interaction_wake(lv_obj_t *object) {
    if(object == nullptr) return;
    lv_obj_add_event_cb(object, interaction_event, LV_EVENT_PRESSED, nullptr);
    const std::uint32_t child_count = lv_obj_get_child_count(object);
    for(std::uint32_t index = 0; index < child_count; ++index) {
        install_interaction_wake(lv_obj_get_child(object,
                                                  static_cast<int32_t>(index)));
    }
}

void connect_forward(moto_connect_action_t action, const char *ssid,
                     const char *password);

void show_page(moto_ui_page_t page, bool reveal_on_same_page = false) {
    if(page < MOTO_UI_PAGE_NAVIGATION || page >= MOTO_UI_PAGE_COUNT) return;
    if(!page_available(page)) {
        page = MOTO_UI_PAGE_NAVIGATION;
    }
    const bool changed = page != ui.page;
    ui.page = page;
    for(int i = 0; i < MOTO_UI_PAGE_COUNT; ++i) {
        if(i == static_cast<int>(page)) {
            lv_obj_remove_flag(ui.pages[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(ui.pages[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    update_page_dots();
    // Navigation state arrives continuously. Only a real page transition or
    // user action may restart the five-second affordance timer.
    if(changed || reveal_on_same_page) reveal_page_dots();
    // A list from a previous visit can be minutes old, and tapping an entry
    // that has since gone quiet fails with 201 "network not found" — which the
    // rider reads as a password problem. Rescanning on entry keeps every row
    // real. Skipped while joined: a scan drops the link and the weather fetch
    // would lose the connection it just paid for; tapping rescan is then an
    // explicit "I want to switch".
    if(changed && page == MOTO_UI_PAGE_CONNECT && !ui.wifi_list.scanning &&
       ui.connect_state.wifi_state != MOTO_UI_LINK_READY) {
        connect_forward(MOTO_CONNECT_SCAN_WIFI, nullptr, nullptr);
    }
}

void step_page(int direction) {
    const int step = direction > 0 ? 1 : -1;
    int next = (static_cast<int>(ui.page) + step + MOTO_UI_PAGE_COUNT) %
               MOTO_UI_PAGE_COUNT;
    // The music/altitude page stays hidden until one of those sources has
    // data. Skip it in the travel direction instead of jumping to a fixed
    // page, which used to trap the gesture against a page that was not there.
    for(int attempt = 0; attempt < MOTO_UI_PAGE_COUNT &&
                           !page_available(static_cast<moto_ui_page_t>(next));
        ++attempt) {
        next = (next + step + MOTO_UI_PAGE_COUNT) % MOTO_UI_PAGE_COUNT;
    }
    const auto requested = static_cast<moto_ui_page_t>(next);
    if(ui.page_callback != nullptr) {
        ui.page_callback(requested, ui.page_callback_context);
    } else {
        show_page(requested, true);
    }
}

void gesture_event(lv_event_t *) {
    lv_indev_t *indev = lv_indev_active();
    if(indev == nullptr) return;
    const lv_dir_t direction = lv_indev_get_gesture_dir(indev);
    if(direction == LV_DIR_LEFT) {
        step_page(1);
    } else if(direction == LV_DIR_RIGHT) {
        step_page(-1);
    } else {
        return;
    }
    reveal_page_dots();
    lv_indev_wait_release(indev);
}

void draw_map_line(lv_layer_t *layer, const lv_draw_line_dsc_t &line) {
    const lv_area_t original_clip = layer->_clip_area;
    lv_area_t visible{
        std::max(original_clip.x1, static_cast<int32_t>(
            std::min(line.p1.x, line.p2.x) - line.width)),
        std::max(original_clip.y1, static_cast<int32_t>(
            std::min(line.p1.y, line.p2.y) - line.width)),
        std::min(original_clip.x2, static_cast<int32_t>(
            std::max(line.p1.x, line.p2.x) + line.width)),
        std::min(original_clip.y2, static_cast<int32_t>(
            std::max(line.p1.y, line.p2.y) + line.width)),
    };
    if(visible.x1 > visible.x2 || visible.y1 > visible.y2) return;
    const float dx = static_cast<float>(line.p2.x - line.p1.x);
    const float dy = static_cast<float>(line.p2.y - line.p1.y);
    constexpr int32_t band_height = 32;
    if(std::abs(dy) <= band_height || std::abs(dx) <= 64.0F ||
       visible.y2 - visible.y1 < band_height) {
        lv_draw_line(layer, &line);
        return;
    }

    // LVGL masks every pixel in a diagonal's bounding rectangle, including
    // the empty space beside a long thin street. Narrow that rectangle per
    // non-overlapping band. Keep the original endpoints so antialiasing and
    // round caps remain identical, including where adjacent bands meet.
    const float slope = dx / dy;
    const float padding = static_cast<float>(line.width) + 2.0F;
    const float minimum_y = static_cast<float>(std::min(line.p1.y, line.p2.y));
    const float maximum_y = static_cast<float>(std::max(line.p1.y, line.p2.y));
    for(int32_t y = visible.y1; y <= visible.y2; y += band_height) {
        lv_area_t band = visible;
        band.y1 = y;
        band.y2 = std::min(y + band_height - 1, visible.y2);
        const float low = std::clamp(static_cast<float>(band.y1) - padding,
                                     minimum_y, maximum_y);
        const float high = std::clamp(static_cast<float>(band.y2) + padding,
                                      minimum_y, maximum_y);
        const float a = line.p1.x + slope * (low - line.p1.y);
        const float b = line.p1.x + slope * (high - line.p1.y);
        band.x1 = std::max(band.x1, static_cast<int32_t>(
            std::floor(std::min(a, b) - padding)));
        band.x2 = std::min(band.x2, static_cast<int32_t>(
            std::ceil(std::max(a, b) + padding)));
        if(band.x1 > band.x2) continue;
        // lv_draw_line copies this clip into its task before dispatching.
        layer->_clip_area = band;
        lv_draw_line(layer, &line);
    }
    layer->_clip_area = original_clip;
}

void draw_map_polyline(lv_event_t *event) {
    lv_obj_t *object = lv_event_get_target_obj(event);
    const auto code = lv_event_get_code(event);
    if(code == LV_EVENT_REFR_EXT_DRAW_SIZE) {
        auto *size = static_cast<int32_t *>(lv_event_get_param(event));
        *size = std::max(*size, lv_obj_get_style_line_width(object, LV_PART_MAIN));
        return;
    }
    if(code != LV_EVENT_DRAW_MAIN) return;
    const auto *polyline = static_cast<const MapPolyline *>(
        lv_event_get_user_data(event));
    if(polyline->points == nullptr || polyline->count < 2) return;
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_area_t object_area;
    lv_obj_get_coords(object, &object_area);
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.base.layer = layer;
    lv_obj_init_draw_line_dsc(object, LV_PART_MAIN, &line);
    for(std::uint16_t index = 1; index < polyline->count; ++index) {
        line.p1 = polyline->points[index - 1];
        line.p2 = polyline->points[index];
        line.p1.x += object_area.x1;
        line.p2.x += object_area.x1;
        line.p1.y += object_area.y1;
        line.p2.y += object_area.y1;
        draw_map_line(layer, line);
        line.round_start = 0;
    }
}

lv_obj_t *create_map_polyline(lv_obj_t *parent, MapPolyline &polyline) {
    lv_obj_t *object = lv_obj_create(parent);
    lv_obj_remove_style_all(object);
    lv_obj_remove_flag(object, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(object, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_user_data(object, &polyline);
    lv_obj_add_event_cb(object, draw_map_polyline, LV_EVENT_ALL, &polyline);
    return object;
}

void set_map_polyline_points(lv_obj_t *object, const lv_point_precise_t *points,
                            std::uint16_t count) {
    auto *polyline = static_cast<MapPolyline *>(lv_obj_get_user_data(object));
    polyline->points = points;
    polyline->count = count;
    lv_obj_invalidate(object);
}

bool apply_route_geometry_frame(bool rebind_lines = true) {
    if(ui.nav_route_point_count < 2) return false;
    bool pixels_changed = false;
    for(std::uint8_t i = 0; i < ui.nav_route_point_count; ++i) {
        const auto x = static_cast<lv_value_precise_t>(
            std::lround(ui.nav_route_x[i]));
        const auto y = static_cast<lv_value_precise_t>(
            std::lround(ui.nav_route_y[i]));
        pixels_changed = pixels_changed || ui.nav_route_points[i].x != x ||
                         ui.nav_route_points[i].y != y;
        ui.nav_route_points[i] = {x, y};
    }
    if(rebind_lines) {
        set_map_polyline_points(ui.nav_route_shadow, ui.nav_route_points,
                                   ui.nav_route_point_count);
        set_map_polyline_points(ui.nav_route, ui.nav_route_points,
                                   ui.nav_route_point_count);
    }
    return pixels_changed || rebind_lines;
}

bool apply_road_geometry_frame(bool rebind_lines = true) {
    if(ui.nav_road_point_count < 2 || ui.nav_road_polyline_count == 0) {
        return false;
    }
    bool pixels_changed = false;
    for(std::uint8_t i = 0; i < ui.nav_road_point_count; ++i) {
        const auto x = static_cast<lv_value_precise_t>(
            std::lround(ui.nav_road_x[i]));
        const auto y = static_cast<lv_value_precise_t>(
            std::lround(ui.nav_road_y[i]));
        pixels_changed = pixels_changed || ui.nav_road_points[i].x != x ||
                         ui.nav_road_points[i].y != y;
        ui.nav_road_points[i] = {x, y};
    }
    if(rebind_lines) {
        for(std::uint8_t i = 0; i < ui.nav_road_polyline_count; ++i) {
            const moto_ui_polyline_span_t span = ui.nav_road_spans[i];
            set_map_polyline_points(
                ui.nav_roads[i],
                &ui.nav_road_points[span.first_point_index],
                span.point_count);
        }
    }
    return pixels_changed || rebind_lines;
}

bool apply_building_geometry_frame(bool rebind_lines = true) {
    if(ui.nav_building_point_count < 3 ||
       ui.nav_building_footprint_count == 0) return false;
    bool pixels_changed = false;
    std::size_t packed_index = 0;
    for(std::uint8_t footprint_index = 0;
        footprint_index < ui.nav_building_footprint_count;
        ++footprint_index) {
        const moto_ui_building_span_t span =
            ui.nav_building_spans[footprint_index];
        for(std::uint8_t point_index = 0; point_index < span.point_count;
            ++point_index) {
            const std::size_t source = span.first_point_index + point_index;
            const auto x = static_cast<lv_value_precise_t>(
                std::lround(ui.nav_building_x[source]));
            const auto y = static_cast<lv_value_precise_t>(
                std::lround(ui.nav_building_y[source]));
            pixels_changed = pixels_changed ||
                ui.nav_building_points[packed_index].x != x ||
                ui.nav_building_points[packed_index].y != y;
            ui.nav_building_points[packed_index++] = {x, y};
        }
        // BLE omits the duplicate closing point; LVGL needs it explicitly.
        const auto closing =
            ui.nav_building_points[packed_index - span.point_count];
        pixels_changed = pixels_changed ||
            ui.nav_building_points[packed_index].x != closing.x ||
            ui.nav_building_points[packed_index].y != closing.y;
        ui.nav_building_points[packed_index] = closing;
        if(rebind_lines) {
            set_map_polyline_points(
                ui.nav_buildings[footprint_index],
                &ui.nav_building_points[packed_index - span.point_count],
                span.point_count + 1U);
        }
        ++packed_index;
    }
    return pixels_changed || rebind_lines;
}

void route_motion_tick(lv_timer_t *) {
    if(ui.nav_route_target_count < 2 || ui.nav_route_point_count < 2) return;
    // 0.39 at 25 ms has approximately the same smoothing time constant as
    // the old 0.56 at 40 ms, but supplies smaller and more frequent steps.
    // Screen coordinates need subpixel precision, not geographic doubles.
    // Float uses the ESP32-S3 FPU for every point in this 40 Hz hot loop.
    const float blend = ui.reduce_motion ? 1.0F : 0.39F;
    bool route_moved = false;
    for(std::uint8_t i = 0; i < ui.nav_route_point_count; ++i) {
        const float dx = ui.nav_route_target_x[i] - ui.nav_route_x[i];
        const float dy = ui.nav_route_target_y[i] - ui.nav_route_y[i];
        if(std::abs(dx) < 0.08F && std::abs(dy) < 0.08F) {
            ui.nav_route_x[i] = ui.nav_route_target_x[i];
            ui.nav_route_y[i] = ui.nav_route_target_y[i];
            continue;
        }
        ui.nav_route_x[i] += dx * blend;
        ui.nav_route_y[i] += dy * blend;
        route_moved = true;
    }
    bool roads_moved = false;
    for(std::uint8_t i = 0; i < ui.nav_road_point_count; ++i) {
        const float dx = ui.nav_road_target_x[i] - ui.nav_road_x[i];
        const float dy = ui.nav_road_target_y[i] - ui.nav_road_y[i];
        if(std::abs(dx) < 0.08F && std::abs(dy) < 0.08F) {
            ui.nav_road_x[i] = ui.nav_road_target_x[i];
            ui.nav_road_y[i] = ui.nav_road_target_y[i];
            continue;
        }
        ui.nav_road_x[i] += dx * blend;
        ui.nav_road_y[i] += dy * blend;
        roads_moved = true;
    }
    bool buildings_moved = false;
    for(std::uint8_t i = 0; i < ui.nav_building_point_count; ++i) {
        const float dx = ui.nav_building_target_x[i] - ui.nav_building_x[i];
        const float dy = ui.nav_building_target_y[i] - ui.nav_building_y[i];
        if(std::abs(dx) < 0.08F && std::abs(dy) < 0.08F) {
            ui.nav_building_x[i] = ui.nav_building_target_x[i];
            ui.nav_building_y[i] = ui.nav_building_target_y[i];
            continue;
        }
        ui.nav_building_x[i] += dx * blend;
        ui.nav_building_y[i] += dy * blend;
        buildings_moved = true;
    }
    // The line objects retain pointers to the mutable point arrays. Ordinary
    // animation therefore only changes those arrays and invalidates the one
    // common map layer. Rebinding every road/building used to invalidate the
    // same 466x232 region dozens of times per frame.
    bool pixels_changed = false;
    if(buildings_moved) {
        pixels_changed = apply_building_geometry_frame(false) || pixels_changed;
    }
    if(roads_moved) {
        pixels_changed = apply_road_geometry_frame(false) || pixels_changed;
    }
    if(route_moved) {
        pixels_changed = apply_route_geometry_frame(false) || pixels_changed;
    }
    if(pixels_changed) lv_obj_invalidate(ui.nav_map);
}

void update_road_geometry(const moto_ui_state_t *state) {
    const std::uint8_t point_count = std::min<std::uint8_t>(
        state->road_point_count, MOTO_UI_ROAD_POINT_CAPACITY);
    const std::uint8_t polyline_count = std::min<std::uint8_t>(
        state->road_polyline_count, MOTO_UI_ROAD_POLYLINE_CAPACITY);
    if(point_count < 2 || polyline_count == 0) {
        ui.nav_road_point_count = 0;
        ui.nav_road_polyline_count = 0;
        ui.nav_road_scene_revision = state->map_scene_revision;
        for(lv_obj_t *road : ui.nav_roads) {
            lv_obj_add_flag(road, LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }

    bool spans_changed =
        ui.nav_road_scene_revision != state->map_scene_revision ||
        ui.nav_road_point_count != point_count ||
        ui.nav_road_polyline_count != polyline_count;
    for(std::uint8_t i = 0; i < point_count; ++i) {
        ui.nav_road_target_x[i] = state->road_points[i].x;
        ui.nav_road_target_y[i] = state->road_points[i].y;
    }
    for(std::uint8_t i = 0; i < polyline_count; ++i) {
        const moto_ui_polyline_span_t next = state->road_polylines[i];
        spans_changed = spans_changed ||
                        ui.nav_road_spans[i].first_point_index !=
                            next.first_point_index ||
                        ui.nav_road_spans[i].point_count != next.point_count ||
                        ui.nav_road_spans[i].road_class != next.road_class;
        ui.nav_road_spans[i] = next;
    }

    // A wide point can move more than 96 px during a perfectly ordinary fast
    // yaw. Treating screen-space distance as a route replacement made the
    // whole map jump. Only topology/revision changes snap; motion interpolates.
    const bool snap = spans_changed || ui.reduce_motion;
    ui.nav_road_point_count = point_count;
    ui.nav_road_polyline_count = polyline_count;
    ui.nav_road_scene_revision = state->map_scene_revision;
    if(snap) {
        for(std::uint8_t i = 0; i < point_count; ++i) {
            ui.nav_road_x[i] = ui.nav_road_target_x[i];
            ui.nav_road_y[i] = ui.nav_road_target_y[i];
        }
    }
    if(spans_changed) {
        for(std::uint8_t i = 0; i < MOTO_UI_ROAD_POLYLINE_CAPACITY; ++i) {
            if(i < polyline_count) {
                const std::uint8_t road_class = ui.nav_road_spans[i].road_class;
                const bool major = road_class <= 2U;
                const bool service = road_class >= 4U;
                lv_obj_set_style_line_width(
                    ui.nav_roads[i], px(major ? 4 : (service ? 2 : 3)), 0);
                lv_obj_set_style_line_color(
                    ui.nav_roads[i],
                    major ? kRoadMajor : (service ? kRoadMinor : kRoadGray), 0);
                lv_obj_remove_flag(ui.nav_roads[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(ui.nav_roads[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }
    if(snap) apply_road_geometry_frame();
}


void update_building_geometry(const moto_ui_state_t *state) {
    const std::uint8_t point_count = std::min<std::uint8_t>(
        state->building_point_count, MOTO_UI_BUILDING_POINT_CAPACITY);
    const std::uint8_t footprint_count = std::min<std::uint8_t>(
        state->building_footprint_count,
        MOTO_UI_BUILDING_FOOTPRINT_CAPACITY);
    if(point_count < 3 || footprint_count == 0) {
        ui.nav_building_point_count = 0;
        ui.nav_building_footprint_count = 0;
        ui.nav_building_scene_revision = state->map_scene_revision;
        for(lv_obj_t *building : ui.nav_buildings) {
            lv_obj_add_flag(building, LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }

    bool spans_changed =
        ui.nav_building_scene_revision != state->map_scene_revision ||
        ui.nav_building_point_count != point_count ||
        ui.nav_building_footprint_count != footprint_count;
    for(std::uint8_t i = 0; i < point_count; ++i) {
        ui.nav_building_target_x[i] = state->building_points[i].x;
        ui.nav_building_target_y[i] = state->building_points[i].y;
    }
    for(std::uint8_t i = 0; i < footprint_count; ++i) {
        const moto_ui_building_span_t next = state->building_footprints[i];
        spans_changed = spans_changed ||
                        ui.nav_building_spans[i].first_point_index !=
                            next.first_point_index ||
                        ui.nav_building_spans[i].point_count !=
                            next.point_count ||
                        ui.nav_building_spans[i].building_class !=
                            next.building_class;
        ui.nav_building_spans[i] = next;
    }

    const bool snap = spans_changed || ui.reduce_motion;
    ui.nav_building_point_count = point_count;
    ui.nav_building_footprint_count = footprint_count;
    ui.nav_building_scene_revision = state->map_scene_revision;
    if(snap) {
        for(std::uint8_t i = 0; i < point_count; ++i) {
            ui.nav_building_x[i] = ui.nav_building_target_x[i];
            ui.nav_building_y[i] = ui.nav_building_target_y[i];
        }
    }
    if(spans_changed) {
        for(std::uint8_t i = 0;
            i < MOTO_UI_BUILDING_FOOTPRINT_CAPACITY; ++i) {
            if(i < footprint_count) {
                const bool landmark =
                    ui.nav_building_spans[i].building_class == 1U;
                lv_obj_set_style_line_color(
                    ui.nav_buildings[i],
                    landmark ? kBuildingLandmark : kBuildingGray, 0);
                lv_obj_set_style_line_width(
                    ui.nav_buildings[i], px(landmark ? 2 : 1), 0);
                lv_obj_remove_flag(ui.nav_buildings[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(ui.nav_buildings[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }
    if(snap) apply_building_geometry_frame();
}

void update_route_geometry(const moto_ui_state_t *state) {
    const std::uint8_t count = std::min<std::uint8_t>(
        state->route_point_count, MOTO_UI_ROUTE_POINT_CAPACITY);
    if(count < 2) {
        ui.nav_route_point_count = 0;
        ui.nav_route_target_count = 0;
        ui.nav_route_identity = state->route_identity;
        ui.nav_route_generation = state->route_generation;
        lv_obj_add_flag(ui.nav_route_shadow, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui.nav_route, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui.nav_marker, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    for(std::uint8_t i = 0; i < count; ++i) {
        ui.nav_route_target_x[i] = state->route_points[i].x;
        ui.nav_route_target_y[i] = state->route_points[i].y;
    }

    // A new route or a wholesale reroute should appear immediately. Ordinary
    // GNSS/IMU updates are blended at 40 Hz so the road glides under the fixed
    // rider marker instead of jumping from one phone fix to the next.
    const bool snap = ui.nav_route_identity != state->route_identity ||
                      ui.nav_route_generation != state->route_generation ||
                      ui.nav_route_point_count != count || ui.reduce_motion;
    ui.nav_route_target_count = count;
    ui.nav_route_point_count = count;
    ui.nav_route_identity = state->route_identity;
    ui.nav_route_generation = state->route_generation;
    if(snap) {
        for(std::uint8_t i = 0; i < count; ++i) {
            ui.nav_route_x[i] = ui.nav_route_target_x[i];
            ui.nav_route_y[i] = ui.nav_route_target_y[i];
        }
    }

    lv_obj_remove_flag(ui.nav_route_shadow, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(ui.nav_route, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(ui.nav_marker, LV_OBJ_FLAG_HIDDEN);
    if(snap) apply_route_geometry_frame();
}

lv_point_precise_t arrow_base(const lv_point_precise_t& previous,
                              const lv_point_precise_t& tip,
                              double head_length = px(24.0)) {
    const double dx = static_cast<double>(tip.x - previous.x);
    const double dy = static_cast<double>(tip.y - previous.y);
    const double length = std::max(1.0, std::hypot(dx, dy));
    const double ux = dx / length;
    const double uy = dy / length;
    return {
        static_cast<lv_value_precise_t>(tip.x - ux * head_length),
        static_cast<lv_value_precise_t>(tip.y - uy * head_length),
    };
}

void draw_arrowhead(lv_layer_t *layer, const lv_area_t& area,
                    const lv_point_precise_t& previous,
                    const lv_point_precise_t& tip) {
    const double dx = static_cast<double>(tip.x - previous.x);
    const double dy = static_cast<double>(tip.y - previous.y);
    const double length = std::max(1.0, std::hypot(dx, dy));
    const double ux = dx / length;
    const double uy = dy / length;
    const auto base = arrow_base(previous, tip);
    const double wing = px(18.0);

    lv_draw_triangle_dsc_t triangle;
    lv_draw_triangle_dsc_init(&triangle);
    triangle.color = kWhite;
    triangle.opa = LV_OPA_COVER;
    triangle.p[0] = {
        static_cast<lv_value_precise_t>(area.x1 + tip.x),
        static_cast<lv_value_precise_t>(area.y1 + tip.y),
    };
    triangle.p[1] = {
        static_cast<lv_value_precise_t>(area.x1 + base.x - uy * wing),
        static_cast<lv_value_precise_t>(area.y1 + base.y + ux * wing),
    };
    triangle.p[2] = {
        static_cast<lv_value_precise_t>(area.x1 + base.x + uy * wing),
        static_cast<lv_value_precise_t>(area.y1 + base.y - ux * wing),
    };
    lv_draw_triangle(layer, &triangle);
}

void draw_maneuver_icon(lv_event_t *event) {
    lv_obj_t *object = lv_event_get_target_obj(event);
    lv_area_t area;
    lv_obj_get_coords(object, &area);
    lv_layer_t *layer = lv_event_get_layer(event);

    lv_point_precise_t points[8]{};
    int count = 0;
    switch(ui.nav_maneuver_type) {
        case MOTO_MANEUVER_RIGHT:
            points[0] = {px(34), px(102)};
            points[1] = {px(34), px(63)};
            points[2] = {px(55), px(42)};
            points[3] = {px(105), px(42)};
            count = 4;
            break;
        case MOTO_MANEUVER_LEFT:
            points[0] = {px(82), px(102)};
            points[1] = {px(82), px(63)};
            points[2] = {px(61), px(42)};
            points[3] = {px(11), px(42)};
            count = 4;
            break;
        case MOTO_MANEUVER_SLIGHT_RIGHT:
            points[0] = {px(36), px(102)};
            points[1] = {px(36), px(72)};
            points[2] = {px(96), px(12)};
            count = 3;
            break;
        case MOTO_MANEUVER_SLIGHT_LEFT:
            points[0] = {px(80), px(102)};
            points[1] = {px(80), px(72)};
            points[2] = {px(20), px(12)};
            count = 3;
            break;
        case MOTO_MANEUVER_UTURN:
            points[0] = {px(88), px(102)};
            points[1] = {px(88), px(50)};
            points[2] = {px(82), px(33)};
            points[3] = {px(69), px(23)};
            points[4] = {px(51), px(20)};
            points[5] = {px(34), px(27)};
            points[6] = {px(25), px(43)};
            points[7] = {px(25), px(84)};
            count = 8;
            break;
        case MOTO_MANEUVER_ROUNDABOUT: {
            lv_draw_line_dsc_t stem;
            lv_draw_line_dsc_init(&stem);
            stem.color = kWhite;
            stem.width = px(11);
            stem.round_start = 1;
            stem.round_end = 1;
            stem.p1 = {static_cast<lv_value_precise_t>(area.x1 + px(58)),
                       static_cast<lv_value_precise_t>(area.y1 + px(101))};
            stem.p2 = {static_cast<lv_value_precise_t>(area.x1 + px(58)),
                       static_cast<lv_value_precise_t>(area.y1 + px(79))};
            lv_draw_line(layer, &stem);

            lv_draw_arc_dsc_t circle;
            lv_draw_arc_dsc_init(&circle);
            circle.color = kWhite;
            circle.width = px(11);
            circle.rounded = 1;
            circle.center = {
                static_cast<int32_t>(area.x1 + px(58)),
                static_cast<int32_t>(area.y1 + px(53)),
            };
            circle.radius = px(27);
            circle.start_angle = 86;
            circle.end_angle = 326;
            lv_draw_arc(layer, &circle);

            const lv_point_precise_t previous = {px(69), px(24)};
            const lv_point_precise_t tip = {px(86), px(36)};
            draw_arrowhead(layer, area, previous, tip);
            return;
        }
        case MOTO_MANEUVER_ARRIVE: {
            lv_draw_line_dsc_t pole;
            lv_draw_line_dsc_init(&pole);
            pole.color = kWhite;
            pole.width = px(11);
            pole.round_start = 1;
            pole.round_end = 1;
            pole.p1 = {static_cast<lv_value_precise_t>(area.x1 + px(42)),
                       static_cast<lv_value_precise_t>(area.y1 + px(101))};
            pole.p2 = {static_cast<lv_value_precise_t>(area.x1 + px(42)),
                       static_cast<lv_value_precise_t>(area.y1 + px(17))};
            lv_draw_line(layer, &pole);

            lv_draw_triangle_dsc_t flag;
            lv_draw_triangle_dsc_init(&flag);
            flag.color = kWhite;
            flag.opa = LV_OPA_COVER;
            flag.p[0] = {
                static_cast<lv_value_precise_t>(area.x1 + px(46)),
                static_cast<lv_value_precise_t>(area.y1 + px(20)),
            };
            flag.p[1] = {
                static_cast<lv_value_precise_t>(area.x1 + px(102)),
                static_cast<lv_value_precise_t>(area.y1 + px(39)),
            };
            flag.p[2] = {
                static_cast<lv_value_precise_t>(area.x1 + px(46)),
                static_cast<lv_value_precise_t>(area.y1 + px(58)),
            };
            lv_draw_triangle(layer, &flag);
            return;
        }
        case MOTO_MANEUVER_STRAIGHT:
        default:
            points[0] = {px(58), px(103)};
            points[1] = {px(58), px(10)};
            count = 2;
            break;
    }

    lv_point_precise_t absolute[8]{};
    const lv_point_precise_t base = arrow_base(points[count - 2],
                                                points[count - 1]);
    for(int i = 0; i < count; ++i) {
        const lv_point_precise_t point = i == count - 1 ? base : points[i];
        absolute[i] = {
            static_cast<lv_value_precise_t>(area.x1 + point.x),
            static_cast<lv_value_precise_t>(area.y1 + point.y),
        };
    }
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.color = kWhite;
    line.width = px(12);
    line.round_start = 1;
    line.round_end = 1;
    line.points = absolute;
    line.point_cnt = count;
    lv_draw_line(layer, &line);
    draw_arrowhead(layer, area, points[count - 2], points[count - 1]);
}

void update_maneuver(moto_maneuver_t maneuver) {
    if(ui.nav_maneuver_type == maneuver) return;
    ui.nav_maneuver_type = maneuver;
    lv_obj_invalidate(ui.nav_maneuver);
}

void draw_segment(lv_layer_t *layer, lv_color_t color, int width,
                  lv_opa_t opacity, const lv_point_precise_t *points,
                  int count) {
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.color = color;
    line.width = width;
    line.opa = opacity;
    line.round_start = 1;
    line.round_end = 1;
    // LVGL's descriptor predates const-correct polyline inputs; the draw task
    // only reads the points for the duration of this call.
    line.points = const_cast<lv_point_precise_t *>(points);
    line.point_cnt = count;
    lv_draw_line(layer, &line);
}

void draw_disc(lv_layer_t *layer, int x, int y, int diameter,
               lv_color_t color, lv_opa_t opacity) {
    lv_draw_rect_dsc_t disc;
    lv_draw_rect_dsc_init(&disc);
    disc.radius = LV_RADIUS_CIRCLE;
    disc.bg_color = color;
    disc.bg_opa = opacity;
    disc.border_opa = LV_OPA_TRANSP;
    const lv_area_t area = {
        x - diameter / 2,
        y - diameter / 2,
        x + diameter / 2,
        y + diameter / 2,
    };
    lv_draw_rect(layer, &disc, &area);
}

void draw_phone_body(lv_layer_t *layer, const lv_area_t& area,
                     lv_color_t color, lv_opa_t opacity) {
    const lv_area_t phone = {
        area.x1 + px(49),
        area.y1 + px(25),
        area.x1 + px(101),
        area.y1 + px(121),
    };
    lv_draw_rect_dsc_t frame;
    lv_draw_rect_dsc_init(&frame);
    frame.radius = px(13);
    frame.bg_opa = LV_OPA_TRANSP;
    frame.border_color = color;
    frame.border_width = px(4);
    frame.border_opa = opacity;
    lv_draw_rect(layer, &frame, &phone);

    const lv_point_precise_t receiver[] = {
        {static_cast<lv_value_precise_t>(area.x1 + px(67)),
         static_cast<lv_value_precise_t>(area.y1 + px(36))},
        {static_cast<lv_value_precise_t>(area.x1 + px(83)),
         static_cast<lv_value_precise_t>(area.y1 + px(36))},
    };
    const lv_point_precise_t home[] = {
        {static_cast<lv_value_precise_t>(area.x1 + px(68)),
         static_cast<lv_value_precise_t>(area.y1 + px(110))},
        {static_cast<lv_value_precise_t>(area.x1 + px(82)),
         static_cast<lv_value_precise_t>(area.y1 + px(110))},
    };
    draw_segment(layer, color, px(3), opacity, receiver, 2);
    draw_segment(layer, color, px(3), opacity, home, 2);
}

void draw_connection_symbol(lv_event_t *event) {
    lv_obj_t *object = lv_event_get_target_obj(event);
    lv_area_t area;
    lv_obj_get_coords(object, &area);
    lv_layer_t *layer = lv_event_get_layer(event);
    const int center_x = area.x1 + px(75);
    const int center_y = area.y1 + px(73);
    const double phase = ui.lifecycle_phase_deg * kPi / 180.0;

    if(ui.lifecycle_visual == LifecycleVisual::Connected) {
        const int pulse = static_cast<int>(px(67) +
            std::lround((std::sin(phase) + 1.0) * px(3.0)));
        lv_draw_arc_dsc_t halo;
        lv_draw_arc_dsc_init(&halo);
        halo.color = kGreen;
        halo.width = px(3);
        halo.opa = LV_OPA_50;
        halo.rounded = 1;
        halo.center = {center_x, center_y};
        halo.radius = pulse;
        halo.start_angle = 0;
        halo.end_angle = 360;
        lv_draw_arc(layer, &halo);
        draw_disc(layer, center_x, center_y, px(92), kGreen, LV_OPA_COVER);
        const lv_point_precise_t check[] = {
            {static_cast<lv_value_precise_t>(area.x1 + px(53)),
             static_cast<lv_value_precise_t>(area.y1 + px(74))},
            {static_cast<lv_value_precise_t>(area.x1 + px(69)),
             static_cast<lv_value_precise_t>(area.y1 + px(89))},
            {static_cast<lv_value_precise_t>(area.x1 + px(99)),
             static_cast<lv_value_precise_t>(area.y1 + px(55))},
        };
        draw_segment(layer, kBlack, px(9), LV_OPA_COVER, check, 3);
        return;
    }

    if(ui.lifecycle_visual == LifecycleVisual::Ready ||
       ui.lifecycle_visual == LifecycleVisual::Planning) {
        const lv_point_precise_t route[] = {
            {static_cast<lv_value_precise_t>(area.x1 + px(34)),
             static_cast<lv_value_precise_t>(area.y1 + px(113))},
            {static_cast<lv_value_precise_t>(area.x1 + px(50)),
             static_cast<lv_value_precise_t>(area.y1 + px(91))},
            {static_cast<lv_value_precise_t>(area.x1 + px(80)),
             static_cast<lv_value_precise_t>(area.y1 + px(98))},
            {static_cast<lv_value_precise_t>(area.x1 + px(111)),
             static_cast<lv_value_precise_t>(area.y1 + px(48))},
        };
        draw_segment(layer, kGraphite, px(12), LV_OPA_COVER, route, 4);
        draw_segment(layer, kWhite, px(5), LV_OPA_COVER, route, 4);
        draw_disc(layer, route[0].x, route[0].y, px(16), kWhite,
                  LV_OPA_COVER);

        lv_draw_arc_dsc_t pin;
        lv_draw_arc_dsc_init(&pin);
        pin.color = kWhite;
        pin.width = px(5);
        pin.opa = LV_OPA_COVER;
        pin.rounded = 1;
        pin.center = {route[3].x, route[3].y};
        pin.radius = px(13);
        pin.start_angle = 0;
        pin.end_angle = 360;
        lv_draw_arc(layer, &pin);
        draw_disc(layer, route[3].x, route[3].y, px(7), kWhite,
                  LV_OPA_COVER);

        if(ui.lifecycle_visual == LifecycleVisual::Planning) {
            // A single travelling bead communicates progress without a
            // processor-heavy full-screen animation.
            const double t =
                static_cast<double>(ui.lifecycle_phase_deg % 120U) / 120.0;
            const int segment = std::min(2, static_cast<int>(t * 3.0));
            const double local = t * 3.0 - segment;
            const int x = static_cast<int>(std::lround(
                route[segment].x +
                (route[segment + 1].x - route[segment].x) * local));
            const int y = static_cast<int>(std::lround(
                route[segment].y +
                (route[segment + 1].y - route[segment].y) * local));
            draw_disc(layer, x, y, px(12), kWhite, LV_OPA_COVER);
        } else {
            const lv_opa_t ready_opa = static_cast<lv_opa_t>(
                150 + std::lround((std::sin(phase) + 1.0) * 40.0));
            draw_disc(layer, route[0].x, route[0].y, px(25), kWhite,
                      ready_opa);
        }
        return;
    }

    draw_phone_body(layer, area, kWhite, LV_OPA_COVER);
    const bool connecting =
        ui.lifecycle_visual == LifecycleVisual::PhoneConnecting;
    const int speed = connecting ? 2 : 1;
    for(int index = 0; index < 3; ++index) {
        lv_draw_arc_dsc_t scan;
        lv_draw_arc_dsc_init(&scan);
        scan.color = index == 0 ? kWhite : kQuiet;
        scan.width = px(index == 0 ? 4 : 3);
        scan.opa = static_cast<lv_opa_t>(220 - index * 55);
        scan.rounded = 1;
        scan.center = {center_x, center_y};
        scan.radius = px(66 - index * 7);
        const int start =
            (static_cast<int>(ui.lifecycle_phase_deg) * speed + index * 112) %
            360;
        scan.start_angle = start;
        scan.end_angle = start + (connecting ? 54 : 34);
        lv_draw_arc(layer, &scan);
    }
    const int orbit_x = static_cast<int>(
        std::lround(center_x + std::sin(phase * speed) * px(66.0)));
    const int orbit_y = static_cast<int>(
        std::lround(center_y - std::cos(phase * speed) * px(66.0)));
    draw_disc(layer, orbit_x, orbit_y, px(connecting ? 11 : 9), kWhite,
              LV_OPA_COVER);
}

void set_layer_opacity(void *object, int32_t opacity) {
    lv_obj_set_style_opa(static_cast<lv_obj_t *>(object), opacity, 0);
}

void apply_lifecycle_content(LifecycleVisual visual) {
    ui.lifecycle_visual = visual;
    const char *kicker = "MOTO GPS / PHONE LINK";
    const char *title = "";
    const char *subtitle = "";
    lv_color_t title_color = kWhite;
    switch(visual) {
        case LifecycleVisual::PhoneOffline:
            title = "连接手机";
            subtitle = "请打开手机应用";
            break;
        case LifecycleVisual::PhoneConnecting:
            title = "正在连接";
            subtitle = "正在建立连接";
            break;
        case LifecycleVisual::Connected:
            title = "已连接";
            subtitle = "连接成功";
            title_color = kGreen;
            break;
        case LifecycleVisual::Ready:
            kicker = "MOTO GPS / READY";
            title = "准备出发";
            subtitle = "请在手机选择目的地";
            break;
        case LifecycleVisual::Planning:
            kicker = "MOTO GPS / ROUTE";
            title = "规划路线中";
            subtitle = "正在规划路线";
            break;
        case LifecycleVisual::Hidden:
            break;
    }
    lv_label_set_text(ui.nav_lifecycle_kicker, kicker);
    lv_label_set_text(ui.nav_lifecycle_title, title);
    lv_label_set_text(ui.nav_lifecycle_subtitle, subtitle);
    lv_obj_set_style_text_color(ui.nav_lifecycle_title, title_color, 0);
    lv_obj_set_style_text_color(ui.nav_lifecycle_subtitle,
                                visual == LifecycleVisual::Connected
                                    ? kGreen : kSoft,
                                0);
    lv_obj_invalidate(ui.nav_lifecycle_symbol);
}

void lifecycle_fade_in();

void lifecycle_fade_out_complete(lv_anim_t *) {
    if(ui.nav_lifecycle == nullptr) return;
    if(ui.lifecycle_target == LifecycleVisual::Hidden) {
        ui.lifecycle_visual = LifecycleVisual::Hidden;
        lv_obj_add_flag(ui.nav_lifecycle, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_opa(ui.nav_lifecycle, LV_OPA_COVER, 0);
        return;
    }
    apply_lifecycle_content(ui.lifecycle_target);
    lifecycle_fade_in();
}

void lifecycle_fade_in() {
    lv_obj_remove_flag(ui.nav_lifecycle, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_opa(ui.nav_lifecycle, LV_OPA_TRANSP, 0);
    lv_anim_t fade;
    lv_anim_init(&fade);
    lv_anim_set_var(&fade, ui.nav_lifecycle);
    lv_anim_set_exec_cb(&fade, set_layer_opacity);
    lv_anim_set_values(&fade, LV_OPA_TRANSP, LV_OPA_COVER);
    lv_anim_set_duration(&fade, 220);
    lv_anim_set_path_cb(&fade, lv_anim_path_ease_out);
    lv_anim_start(&fade);
}

void transition_lifecycle(LifecycleVisual next) {
    if(ui.nav_lifecycle == nullptr) return;
    if(next == ui.lifecycle_target &&
       (next == ui.lifecycle_visual ||
        lv_obj_has_flag(ui.nav_lifecycle, LV_OBJ_FLAG_HIDDEN))) {
        return;
    }
    ui.lifecycle_target = next;
    lv_anim_delete(ui.nav_lifecycle, set_layer_opacity);
    if(ui.reduce_motion) {
        if(next == LifecycleVisual::Hidden) {
            ui.lifecycle_visual = LifecycleVisual::Hidden;
            lv_obj_add_flag(ui.nav_lifecycle, LV_OBJ_FLAG_HIDDEN);
        } else {
            apply_lifecycle_content(next);
            lv_obj_remove_flag(ui.nav_lifecycle, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_opa(ui.nav_lifecycle, LV_OPA_COVER, 0);
        }
        return;
    }
    if(ui.lifecycle_visual == LifecycleVisual::Hidden ||
       lv_obj_has_flag(ui.nav_lifecycle, LV_OBJ_FLAG_HIDDEN)) {
        if(next == LifecycleVisual::Hidden) return;
        apply_lifecycle_content(next);
        lifecycle_fade_in();
        return;
    }

    lv_anim_t fade;
    lv_anim_init(&fade);
    lv_anim_set_var(&fade, ui.nav_lifecycle);
    lv_anim_set_exec_cb(&fade, set_layer_opacity);
    lv_anim_set_values(&fade,
                       lv_obj_get_style_opa(ui.nav_lifecycle, LV_PART_MAIN),
                       LV_OPA_TRANSP);
    lv_anim_set_duration(&fade, 140);
    lv_anim_set_path_cb(&fade, lv_anim_path_ease_in);
    lv_anim_set_completed_cb(&fade, lifecycle_fade_out_complete);
    lv_anim_start(&fade);
}

LifecycleVisual desired_lifecycle_visual() {
    if(ui.demo_active) {
        return LifecycleVisual::Hidden;
    }
    if(ui.phone_connection == MOTO_UI_PHONE_OFFLINE) {
        return LifecycleVisual::PhoneOffline;
    }
    if(ui.phone_connection == MOTO_UI_PHONE_CONNECTING) {
        return LifecycleVisual::PhoneConnecting;
    }
    if(ui.lifecycle_success_active) {
        return LifecycleVisual::Connected;
    }
    if(ui.navigation_has_guidance) {
        return LifecycleVisual::Hidden;
    }
    if(ui.navigation_route_request_in_flight) {
        return LifecycleVisual::Planning;
    }
    return LifecycleVisual::Ready;
}

void refresh_lifecycle() {
    transition_lifecycle(desired_lifecycle_visual());
}

void lifecycle_tick(lv_timer_t *) {
    if(ui.reduce_motion || ui.nav_lifecycle_symbol == nullptr ||
       ui.lifecycle_visual == LifecycleVisual::Hidden) {
        return;
    }
    const std::uint16_t step =
        ui.lifecycle_visual == LifecycleVisual::PhoneConnecting ? 9U : 5U;
    ui.lifecycle_phase_deg =
        static_cast<std::uint16_t>((ui.lifecycle_phase_deg + step) % 360U);
    lv_obj_invalidate(ui.nav_lifecycle_symbol);
}

void connection_success_timeout(lv_timer_t *timer) {
    lv_timer_pause(timer);
    ui.lifecycle_success_active = false;
    refresh_lifecycle();
}

void set_navigation_guidance_visible(bool visible) {
    lv_obj_t *objects[] = {
        ui.nav_maneuver,
        ui.nav_distance,
        ui.nav_unit,
        ui.nav_progress,
    };
    for(lv_obj_t *object : objects) {
        if(visible) {
            lv_obj_remove_flag(object, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(object, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if(!visible) lv_obj_add_flag(ui.nav_limit, LV_OBJ_FLAG_HIDDEN);
}

void update_nav_status(const moto_ui_state_t *state) {
    const char *text = "";
    lv_color_t color = kQuiet;
    if(ui.demo_active) {
        lv_label_set_text(ui.nav_status, "演示模式");
        lv_obj_set_style_text_color(ui.nav_status, kWhite, 0);
        return;
    }
    if(state->mode != MOTO_UI_ARRIVED && state->route_point_count < 2) {
        // Empty navigation states are rendered by the full lifecycle surface,
        // never by a tiny diagnostic caption floating in a black screen.
        lv_label_set_text(ui.nav_status, "");
        return;
    }
    switch(state->mode) {
        case MOTO_UI_ACQUIRING_FIX: text = "正在定位"; color = kAmber; break;
        case MOTO_UI_REROUTING: text = "重新规划"; color = kAmber; break;
        case MOTO_UI_OFFLINE: text = "离线路线"; color = kQuiet; break;
        case MOTO_UI_ARRIVED: text = "已到达"; color = kGreen; break;
        case MOTO_UI_NAVIGATING:
            if(state->online == 0) text = "热点未连接";
            break;
    }
    lv_label_set_text(ui.nav_status, text);
    lv_obj_set_style_text_color(ui.nav_status, color, 0);
}

void update_navigation(const moto_ui_state_t *state) {
    update_building_geometry(state);
    update_road_geometry(state);
    update_route_geometry(state);
    update_maneuver(state->maneuver);
    update_nav_status(state);

    // Never suggest "go straight for 0 m" while there is no route. Waiting is
    // a connection state, not actionable navigation guidance.
    const bool has_guidance = ui.demo_active ||
                              state->mode == MOTO_UI_ARRIVED ||
                              state->route_point_count >= 2;
    ui.navigation_has_guidance = has_guidance;
    ui.navigation_route_request_in_flight =
        state->route_request_in_flight != 0;
    set_navigation_guidance_visible(has_guidance);
    refresh_lifecycle();
    if(!has_guidance) return;

    char value[16];
    const char *unit = "m";
    if(state->distance_to_maneuver_m >= 1000) {
        std::snprintf(value, sizeof(value), "%.1f",
                      state->distance_to_maneuver_m / 1000.0);
        unit = "km";
    } else {
        std::snprintf(value, sizeof(value), "%u",
                      static_cast<unsigned>(state->distance_to_maneuver_m));
    }
    if(state->mode == MOTO_UI_ARRIVED) std::snprintf(value, sizeof(value), "0");
    lv_label_set_text(ui.nav_distance, value);
    lv_label_set_text(ui.nav_unit, unit);
    // This number is never the total trip distance. Its physical attachment to
    // the maneuver glyph makes that meaning clear without an explanatory label.
    lv_obj_align(ui.nav_distance, LV_ALIGN_TOP_LEFT, px(151), px(244));
    lv_obj_align_to(ui.nav_unit, ui.nav_distance, LV_ALIGN_OUT_RIGHT_BOTTOM,
                    px(6), px(-7));

    lv_arc_set_value(ui.nav_progress,
                     std::min<int>(100, state->route_progress_percent));
    lv_obj_set_style_arc_color(ui.nav_progress, traffic_color(state->traffic),
                               LV_PART_INDICATOR);

    if(state->speed_limit_kph > 0) {
        char limit[8];
        std::snprintf(limit, sizeof(limit), "%u",
                      static_cast<unsigned>(state->speed_limit_kph));
        lv_label_set_text(ui.nav_limit_value, limit);
        lv_obj_remove_flag(ui.nav_limit, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(ui.nav_limit, LV_OBJ_FLAG_HIDDEN);
    }
}

void update_weather(const moto_weather_state_t *state) {
    if(ui.weather_temperature == nullptr) return;
    const auto has_text = [](const char *text) {
        return text != nullptr && text[0] != '\0';
    };
    lv_label_set_text(ui.weather_city,
                      has_text(state->city) ? state->city : "--");
    lv_label_set_text(ui.weather_condition,
                      has_text(state->condition) ? state->condition : "--");

    char temperature[12];
    char humidity[8];
    if(state->valid) {
        // Negative temperatures must keep their sign; %d already does that.
        std::snprintf(temperature, sizeof(temperature), "%d°",
                      static_cast<int>(state->temperature_c));
        std::snprintf(humidity, sizeof(humidity), "%u%%",
                      static_cast<unsigned>(state->humidity_percent));
    } else {
        std::snprintf(temperature, sizeof(temperature), "--");
        std::snprintf(humidity, sizeof(humidity), "--");
    }
    lv_label_set_text(ui.weather_temperature, temperature);
    lv_label_set_text(ui.weather_humidity, humidity);

    char low[12];
    char high[12];
    char wind[16];
    if(state->valid) {
        std::snprintf(low, sizeof(low), "%d°",
                      static_cast<int>(state->temperature_min_c));
        std::snprintf(high, sizeof(high), "%d°",
                      static_cast<int>(state->temperature_max_c));
        std::snprintf(wind, sizeof(wind), "%u m/s",
                      static_cast<unsigned>(state->wind_speed_mps));
    } else {
        std::snprintf(low, sizeof(low), "--");
        std::snprintf(high, sizeof(high), "--");
        std::snprintf(wind, sizeof(wind), "--");
    }
    lv_label_set_text(ui.weather_temp_min, low);
    lv_label_set_text(ui.weather_temp_max, high);
    lv_label_set_text(ui.weather_wind, wind);

    // Without a reading the markers rest at the low end of each scale instead
    // of pointing at a value that was never measured.
    place_weather_marker(ui.weather_temp_marker, kWeatherCenterX,
                         kWeatherTempRadius,
                         weather_temp_angle(state->valid
                                                ? state->temperature_c
                                                : kWeatherTempMinC));
    place_weather_marker(ui.weather_humidity_marker, kWeatherHumCenterY,
                         kWeatherHumRadius,
                         weather_humidity_angle(state->valid
                                                    ? state->humidity_percent
                                                    : 0));

    lv_label_set_text(ui.weather_status,
                      has_text(state->status) ? state->status : "");
}

// ---------------------------------------------------------------------------
// Compass dial
//
// Modelled on an aircraft heading indicator: the card (ticks, 30-degree
// numbers, N/E/S/W) rotates under a fixed index, while the aircraft symbol and
// the two readouts stay put. Easing is two-stage on purpose - a slow low-pass
// on the sensor value and a chase on the drawn angle - so hand tremor never
// reaches the dial and a real turn still settles quickly, without snapping.
double wrap_deg(double degrees) {
    while(degrees > 180.0) degrees -= 360.0;
    while(degrees <= -180.0) degrees += 360.0;
    return degrees;
}

double g_compass_target = 0.0;
double g_compass_display = 0.0;
bool g_compass_have_target = false;

void draw_compass_dial(double heading) {
    if(ui.compass_canvas == nullptr) return;

    lv_layer_t layer;
    lv_canvas_init_layer(ui.compass_canvas, &layer);
    lv_canvas_fill_bg(ui.compass_canvas, kBlack, LV_OPA_COVER);

    const int cx = px(180);
    const int cy = px(180);

    lv_draw_arc_dsc_t rim;
    lv_draw_arc_dsc_init(&rim);
    rim.color = kGraphite;
    rim.width = px(2);
    rim.rounded = 0;
    rim.opa = LV_OPA_COVER;
    rim.center.x = static_cast<lv_coord_t>(cx);
    rim.center.y = static_cast<lv_coord_t>(cy);
    rim.radius = static_cast<std::uint16_t>(px(179));
    rim.start_angle = 0;
    rim.end_angle = 359.9;
    lv_draw_arc(&layer, &rim);

    // 72 ticks, every 5 degrees: long at 30, medium at 10, short otherwise.
    // The four 45-degree diagonals are picked out in the accent colour.
    for(int i = 0; i < 72; ++i) {
        const double screen = (i * 5.0 - heading) * kPi / 180.0;
        const double sin_a = std::sin(screen);
        const double cos_a = std::cos(screen);
        const bool major = (i % 6) == 0;
        const bool half = (i % 3) == 0;
        const double outer = px(163.0);
        const double inner = px(major ? 144.0 : (half ? 151.0 : 156.0));

        lv_draw_line_dsc_t tick;
        lv_draw_line_dsc_init(&tick);
        tick.color = ((i % 18) == 9) ? kHotRead : kSoft;
        tick.width = px(major ? 3 : 2);
        tick.opa = LV_OPA_COVER;
        tick.round_start = 0;
        tick.round_end = 0;
        tick.p1.x = static_cast<lv_value_precise_t>(cx + sin_a * outer);
        tick.p1.y = static_cast<lv_value_precise_t>(cy - cos_a * outer);
        tick.p2.x = static_cast<lv_value_precise_t>(cx + sin_a * inner);
        tick.p2.y = static_cast<lv_value_precise_t>(cy - cos_a * inner);
        lv_draw_line(&layer, &tick);
    }

    // Every 30 degrees carries either a cardinal or a two-digit number, and all
    // twelve sit on the same ring, exactly as on the reference instrument: the
    // cardinals are not an inner circle, they simply replace 0/9/18/27. The
    // letters are a step larger than the digits, no more.
    static const char *const kCardinals[4] = {"N", "E", "S", "W"};
    // The strings must outlive the draw task: lv_draw_label only queues the
    // pointer and paints when the layer is finished, so a stack buffer here
    // means every position renders whatever the last loop iteration left -
    // which is exactly how all twelve marks once came out as "33".
    static char tick_text[12][4];
    for(int i = 0; i < 72; i += 6) {
        const double screen = (i * 5.0 - heading) * kPi / 180.0;
        const double sin_a = std::sin(screen);
        const double cos_a = std::cos(screen);
        char *text = tick_text[i / 6];
        const lv_font_t *font = &lv_font_montserrat_14;
        if((i % 18) == 0) {
            std::snprintf(text, sizeof(tick_text[0]), "%s", kCardinals[i / 18]);
            font = &lv_font_montserrat_24;
        } else {
            std::snprintf(text, sizeof(tick_text[0]), "%d", i / 2);
        }
        const double radius = 128.0;
        lv_draw_label_dsc_t label;
        lv_draw_label_dsc_init(&label);
        label.text = text;
        // The four cardinals carry the accent colour so the cardinal points
        // stand out from the plain numbers at a glance.
        label.color = ((i % 18) == 0) ? kHotRead : kSoft;
        label.font = font;
        label.align = LV_TEXT_ALIGN_CENTER;
        const double tx = static_cast<double>(cx) + sin_a * px(radius);
        const double ty = static_cast<double>(cy) - cos_a * px(radius);
        lv_area_t area;
        area.x1 = static_cast<lv_coord_t>(tx - px(18));
        area.y1 = static_cast<lv_coord_t>(ty - px(11));
        area.x2 = static_cast<lv_coord_t>(tx + px(18));
        area.y2 = static_cast<lv_coord_t>(ty + px(11));
        lv_draw_label(&layer, &label, &area);
    }

    const auto fill = [&](double x1, double y1, double x2, double y2,
                          lv_color_t color) {
        lv_draw_rect_dsc_t rect;
        lv_draw_rect_dsc_init(&rect);
        rect.bg_color = color;
        rect.bg_opa = LV_OPA_COVER;
        rect.radius = 1;
        lv_area_t area;
        area.x1 = static_cast<lv_coord_t>(px(x1));
        area.y1 = static_cast<lv_coord_t>(px(y1));
        area.x2 = static_cast<lv_coord_t>(px(x2));
        area.y2 = static_cast<lv_coord_t>(px(y2));
        lv_draw_rect(&layer, &rect, &area);
    };

    // Fixed airframe, drawn last so it always sits over the card.
    fill(176, 122, 184, 221, kSoft);
    fill(128, 146, 232, 156, kSoft);
    fill(156, 208, 204, 216, kSoft);
    fill(176, 8, 184, 24, kHotRead);

    lv_canvas_finish_layer(ui.compass_canvas, &layer);
}

void compass_tick(lv_timer_t *timer) {
    LV_UNUSED(timer);
    // Hidden pages cost nothing: the dial is only repainted while it is the one
    // on screen, so panning between pages never fights with this timer.
    if(ui.page != MOTO_UI_PAGE_COMPASS) return;
    if(ui.compass_canvas == nullptr || !g_compass_have_target) return;
    const double diff = wrap_deg(g_compass_target - g_compass_display);
    if(std::fabs(diff) < 0.05) return;
    g_compass_display = wrap_deg(g_compass_display + diff * 0.22);
    draw_compass_dial(g_compass_display);
}

void update_compass(const moto_ui_state_t *state) {
    char heading[12];
    std::snprintf(heading, sizeof(heading), "%03u°",
                  static_cast<unsigned>(state->heading_deg % 360));
    lv_label_set_text(ui.compass_heading, heading);

    char speed[8];
    std::snprintf(speed, sizeof(speed), "%u",
                  static_cast<unsigned>(state->speed_kph));
    lv_label_set_text(ui.compass_speed, speed);

    // Stage one of the easing: the target itself follows the sensor slowly, so
    // a few degrees of shake never become a visible wobble.
    const double sensor = static_cast<double>(state->heading_deg % 360);
    if(!g_compass_have_target) {
        g_compass_target = wrap_deg(sensor);
        g_compass_display = g_compass_target;
        g_compass_have_target = true;
        draw_compass_dial(g_compass_display);
        return;
    }
    g_compass_target =
        wrap_deg(g_compass_target + wrap_deg(sensor - g_compass_target) * 0.18);
}


void update_music_view() {
    lv_label_set_text(ui.music_source, ui.music.connected ? ui.music_source_text : "手机未连接");
    lv_label_set_text(ui.music_title, ui.music_title_text);
    lv_label_set_text(ui.music_artist, ui.music_artist_text);
    lv_label_set_text(ui.music_button_labels[1], ui.music.playing ? "II" : ">");
    lv_label_set_text(ui.music_button_labels[3], ui.music.liked ? "已喜欢" : "喜欢");
    if(ui.music.like_available) {
        lv_obj_remove_flag(ui.music_buttons[3], LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(ui.music_buttons[3], LV_OBJ_FLAG_HIDDEN);
    }
    lv_obj_set_style_border_color(ui.music_disc,
                                  ui.music.playing ? kIce : kGraphite, 0);
}

void music_button_event(lv_event_t *event) {
    const auto command = static_cast<moto_music_command_t>(
        reinterpret_cast<std::intptr_t>(lv_event_get_user_data(event)));
    if(command == MOTO_MUSIC_TOGGLE_PLAYBACK) {
        ui.music.playing = ui.music.playing == 0;
    } else if(command == MOTO_MUSIC_LIKE && ui.music.like_available) {
        ui.music.liked = 1;
    }
    update_music_view();
    if(ui.music_callback != nullptr) ui.music_callback(command, ui.music_callback_context);
}

void create_page_dots() {
    for(int i = 0; i < MOTO_UI_PAGE_COUNT; ++i) {
        ui.page_dots[i] = lv_obj_create(ui.screen);
        lv_obj_remove_style_all(ui.page_dots[i]);
        lv_obj_set_size(ui.page_dots[i], px(5), px(5));
        lv_obj_set_y(ui.page_dots[i], px(337));
        lv_obj_set_style_bg_opa(ui.page_dots[i], LV_OPA_COVER, 0);
        lv_obj_set_style_radius(ui.page_dots[i], px(3), 0);
        lv_obj_clear_flag(ui.page_dots[i], LV_OBJ_FLAG_CLICKABLE);
    }
    ui.page_dots_timer = lv_timer_create(hide_page_dots,
                                         kPageDotsVisibleMs, nullptr);
    update_page_dots();
    reveal_page_dots();
}

void create_navigation_page() {
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_NAVIGATION];
    ui.nav_map = make_layer(page);
    // The map is the topmost hit target across most of the navigation page.
    // Forward swipe gestures to the page/screen. Local demo activation is not
    // bound to a long press: a glove, mount or palm must never replace active
    // phone guidance with the built-in fixture while riding.
    lv_obj_add_flag(ui.nav_map, LV_OBJ_FLAG_EVENT_BUBBLE);
    lv_obj_add_flag(ui.nav_map, LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_set_height(ui.nav_map, px(232));

    // Real building footprints are quiet closed outlines beneath both roads
    // and the selected route. No inferred rectangles or decorative fill is
    // generated on-device.
    for(std::uint8_t i = 0;
        i < MOTO_UI_BUILDING_FOOTPRINT_CAPACITY; ++i) {
        ui.nav_buildings[i] = create_map_polyline(ui.nav_map,
                                                  ui.nav_building_lines[i]);
        lv_obj_set_size(ui.nav_buildings[i], MOTO_UI_CANVAS_WIDTH, px(232));
        lv_obj_set_style_line_width(ui.nav_buildings[i], px(1), 0);
        lv_obj_set_style_line_color(ui.nav_buildings[i], kBuildingGray, 0);
        lv_obj_set_style_line_opa(ui.nav_buildings[i], LV_OPA_COVER, 0);
        lv_obj_set_style_line_rounded(ui.nav_buildings[i], false, 0);
        lv_obj_add_flag(ui.nav_buildings[i], LV_OBJ_FLAG_HIDDEN);
    }

    // Quiet, real street context sits behind the selected route. Each road is
    // its own LVGL line so disconnected streets are never joined by a fake
    // diagonal. The bundled Jinan fixture uses all eight bounded slots; a
    // future online provider must simplify its response to the same limit.
    for(std::uint8_t i = 0; i < MOTO_UI_ROAD_POLYLINE_CAPACITY; ++i) {
        ui.nav_roads[i] = create_map_polyline(ui.nav_map, ui.nav_road_lines[i]);
        lv_obj_set_size(ui.nav_roads[i], MOTO_UI_CANVAS_WIDTH, px(232));
        lv_obj_set_style_line_width(ui.nav_roads[i], px(3), 0);
        lv_obj_set_style_line_color(ui.nav_roads[i], kRoadGray, 0);
        lv_obj_set_style_line_opa(ui.nav_roads[i], LV_OPA_COVER, 0);
        lv_obj_set_style_line_rounded(ui.nav_roads[i], true, 0);
        lv_obj_add_flag(ui.nav_roads[i], LV_OBJ_FLAG_HIDDEN);
    }

    ui.nav_route_shadow = create_map_polyline(ui.nav_map, ui.nav_route_shadow_line);
    lv_obj_set_size(ui.nav_route_shadow, MOTO_UI_CANVAS_WIDTH, px(232));
    lv_obj_set_style_line_width(ui.nav_route_shadow, px(13), 0);
    lv_obj_set_style_line_color(ui.nav_route_shadow, kGraphite, 0);
    lv_obj_set_style_line_rounded(ui.nav_route_shadow, true, 0);
    ui.nav_route = create_map_polyline(ui.nav_map, ui.nav_route_line);
    lv_obj_set_size(ui.nav_route, MOTO_UI_CANVAS_WIDTH, px(232));
    lv_obj_set_style_line_width(ui.nav_route, px(6), 0);
    lv_obj_set_style_line_color(ui.nav_route, kWhite, 0);
    lv_obj_set_style_line_rounded(ui.nav_route, true, 0);
    ui.nav_route_motion_timer = lv_timer_create(route_motion_tick,
                                                 kRouteMotionFrameMs,
                                                 nullptr);

    ui.nav_marker = lv_obj_create(ui.nav_map);
    lv_obj_remove_style_all(ui.nav_marker);
    lv_obj_set_size(ui.nav_marker, px(35), px(37));
    lv_obj_set_pos(ui.nav_marker, px(163), px(177));
    lv_obj_clear_flag(ui.nav_marker, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ui.nav_marker, draw_vehicle_marker,
                        LV_EVENT_DRAW_MAIN_END, nullptr);

    ui.nav_status = make_label(page, &moto_font_cn_16, kAmber, "");
    lv_obj_set_width(ui.nav_status, px(220));
    lv_obj_set_style_text_align(ui.nav_status, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(ui.nav_status, LV_ALIGN_TOP_MID, 0, px(16));

    // The next action is the navigation page's single visual hero. The short
    // road window above is deliberately quieter and contains no fake side
    // streets; this standard symbol must be understood in one glance.
    ui.nav_maneuver = lv_obj_create(page);
    lv_obj_remove_style_all(ui.nav_maneuver);
    lv_obj_set_size(ui.nav_maneuver, px(116), px(108));
    lv_obj_set_pos(ui.nav_maneuver, px(29), px(220));
    lv_obj_clear_flag(ui.nav_maneuver, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ui.nav_maneuver, draw_maneuver_icon,
                        LV_EVENT_DRAW_MAIN_END, nullptr);

    ui.nav_distance = make_label(page, &lv_font_montserrat_48, kWhite, "300");
    ui.nav_unit = make_label(page, &lv_font_montserrat_20, kQuiet, "m");

    ui.nav_limit = lv_obj_create(page);
    lv_obj_set_size(ui.nav_limit, px(61), px(61));
    // Keep the optional demo/SDK-provided value inside the circular safe area.
    // Real AMap Web-Service snapshots use zero and remain hidden because that
    // API does not return a road speed limit.
    lv_obj_set_pos(ui.nav_limit, px(248), px(238));
    lv_obj_set_style_radius(ui.nav_limit, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(ui.nav_limit, kWhite, 0);
    lv_obj_set_style_bg_opa(ui.nav_limit, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(ui.nav_limit, kRed, 0);
    lv_obj_set_style_border_width(ui.nav_limit, px(6), 0);
    lv_obj_set_style_pad_all(ui.nav_limit, 0, 0);
    lv_obj_clear_flag(ui.nav_limit, LV_OBJ_FLAG_CLICKABLE);
    ui.nav_limit_value = make_label(ui.nav_limit, &lv_font_montserrat_28, kBlack, "70");
    lv_obj_center(ui.nav_limit_value);

    ui.nav_progress = lv_arc_create(page);
    lv_obj_set_size(ui.nav_progress, px(316), px(316));
    lv_obj_center(ui.nav_progress);
    lv_arc_set_rotation(ui.nav_progress, 48);
    lv_arc_set_bg_angles(ui.nav_progress, 0, 84);
    lv_arc_set_range(ui.nav_progress, 0, 100);
    lv_arc_set_value(ui.nav_progress, 24);
    lv_obj_remove_style(ui.nav_progress, nullptr, LV_PART_KNOB);
    lv_obj_clear_flag(ui.nav_progress, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(ui.nav_progress, px(3), LV_PART_MAIN);
    lv_obj_set_style_arc_color(ui.nav_progress, kGraphite, LV_PART_MAIN);
    lv_obj_set_style_arc_width(ui.nav_progress, px(4), LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(ui.nav_progress, kIce, LV_PART_INDICATOR);
    lv_obj_move_to_index(ui.nav_progress, 0);

    // Connection lifecycle overlay. The composition follows the same circular
    // safe area as the navigation instrument and intentionally uses one hero
    // symbol instead of a dashboard of technical status labels.
    ui.nav_lifecycle = make_layer(page);
    lv_obj_set_style_bg_color(ui.nav_lifecycle, kBlack, 0);
    lv_obj_set_style_bg_opa(ui.nav_lifecycle, LV_OPA_COVER, 0);
    lv_obj_add_flag(ui.nav_lifecycle, LV_OBJ_FLAG_EVENT_BUBBLE);
    lv_obj_add_flag(ui.nav_lifecycle, LV_OBJ_FLAG_GESTURE_BUBBLE);

    ui.nav_lifecycle_kicker = make_label(
        ui.nav_lifecycle, &lv_font_montserrat_16, kQuiet,
        "MOTO GPS / PHONE LINK");
    lv_obj_set_style_text_letter_space(ui.nav_lifecycle_kicker, px(2), 0);
    lv_obj_align(ui.nav_lifecycle_kicker, LV_ALIGN_TOP_MID, 0, px(39));

    ui.nav_lifecycle_symbol = lv_obj_create(ui.nav_lifecycle);
    lv_obj_remove_style_all(ui.nav_lifecycle_symbol);
    lv_obj_set_size(ui.nav_lifecycle_symbol, px(150), px(150));
    lv_obj_align(ui.nav_lifecycle_symbol, LV_ALIGN_TOP_MID, 0, px(61));
    lv_obj_clear_flag(ui.nav_lifecycle_symbol, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ui.nav_lifecycle_symbol, draw_connection_symbol,
                        LV_EVENT_DRAW_MAIN_END, nullptr);

    ui.nav_lifecycle_title = make_label(
        ui.nav_lifecycle, &moto_font_cn_28, kWhite, "连接手机");
    lv_obj_set_width(ui.nav_lifecycle_title, px(310));
    lv_obj_set_style_text_align(ui.nav_lifecycle_title,
                                LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_letter_space(ui.nav_lifecycle_title, 0, 0);
    lv_obj_align(ui.nav_lifecycle_title, LV_ALIGN_TOP_MID, 0, px(231));

    ui.nav_lifecycle_subtitle = make_label(
        ui.nav_lifecycle, &moto_font_cn_16, kSoft, "请打开手机应用");
    lv_obj_set_width(ui.nav_lifecycle_subtitle, px(280));
    lv_obj_set_style_text_align(ui.nav_lifecycle_subtitle,
                                LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(ui.nav_lifecycle_subtitle, LV_ALIGN_TOP_MID, 0, px(278));

    ui.nav_lifecycle_timer = lv_timer_create(lifecycle_tick, 40, nullptr);
    ui.nav_success_timer = lv_timer_create(connection_success_timeout,
                                            kConnectionSuccessHoldMs,
                                            nullptr);
    lv_timer_pause(ui.nav_success_timer);
    apply_lifecycle_content(LifecycleVisual::PhoneOffline);
    ui.lifecycle_target = LifecycleVisual::PhoneOffline;
}

void create_weather_page() {
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_WEATHER];

    // The dial is one pre-rendered bitmap, not a stack of LVGL arcs. Ten
    // full-size lv_arc objects made the panel redraw every arc segment on every
    // frame and the frame rate collapsed from 25 to 0.2 fps. Drawing the static
    // dial once into a canvas leaves the per-frame cost at a single image blit
    // plus the two markers that actually move.
    constexpr int kCanvasSize = MOTO_UI_CANVAS_WIDTH;
    static void *canvas_buffer = nullptr;
    if(canvas_buffer == nullptr) {
        canvas_buffer = lv_malloc(static_cast<std::size_t>(kCanvasSize) *
                                  kCanvasSize * 2);
        if(canvas_buffer == nullptr) return;
    }

    lv_obj_t *canvas = lv_canvas_create(page);
    lv_obj_set_pos(canvas, 0, 0);
    lv_canvas_set_buffer(canvas, canvas_buffer, kCanvasSize, kCanvasSize,
                         LV_COLOR_FORMAT_RGB565);
    lv_canvas_fill_bg(canvas, kBlack, LV_OPA_COVER);

    lv_layer_t layer;
    lv_canvas_init_layer(canvas, &layer);

    const int temp_cx = px(kWeatherCenterX);
    const int temp_cy = px(kWeatherCenterX);
    const int hum_cy = px(kWeatherHumCenterY);
    const int temp_radius = px(kWeatherTempRadius);
    const int hum_radius = px(kWeatherHumRadius);
    const int temp_width = px(kWeatherTempWidth);
    const int hum_width = px(kWeatherHumWidth);

    const lv_color_t cold = LV_COLOR_MAKE(0x2F, 0x5F, 0xBF);
    const lv_color_t mild = LV_COLOR_MAKE(0x3E, 0x9B, 0x57);
    const lv_color_t hot = LV_COLOR_MAKE(0xB4, 0x55, 0x3C);

    // The descriptor radius is the outer edge, so half the stroke is added to
    // keep the painted band centred on the design radius.
    const auto draw_band = [&](int center_y, int radius, int width,
                               int start_deg, int end_deg, lv_color_t color) {
        lv_draw_arc_dsc_t dsc;
        lv_draw_arc_dsc_init(&dsc);
        dsc.color = color;
        dsc.width = width;
        dsc.rounded = 0;
        dsc.opa = LV_OPA_COVER;
        dsc.center.x = static_cast<lv_coord_t>(temp_cx);
        dsc.center.y = static_cast<lv_coord_t>(center_y);
        dsc.radius = static_cast<std::uint16_t>(radius + width / 2);
        dsc.start_angle = start_deg;
        dsc.end_angle = end_deg;
        lv_draw_arc(&layer, &dsc);
    };

    const auto draw_segment = [&](double x1, double y1, double x2, double y2,
                                  lv_color_t color, int width) {
        lv_draw_line_dsc_t dsc;
        lv_draw_line_dsc_init(&dsc);
        dsc.color = color;
        dsc.width = width;
        dsc.opa = LV_OPA_COVER;
        dsc.round_start = 0;
        dsc.round_end = 0;
        dsc.p1.x = static_cast<lv_value_precise_t>(px(x1));
        dsc.p1.y = static_cast<lv_value_precise_t>(px(y1));
        dsc.p2.x = static_cast<lv_value_precise_t>(px(x2));
        dsc.p2.y = static_cast<lv_value_precise_t>(px(y2));
        lv_draw_line(&layer, &dsc);
    };

    const auto draw_number = [&](double center_x, double center_y,
                                 const char *text) {
        lv_draw_label_dsc_t dsc;
        lv_draw_label_dsc_init(&dsc);
        // dsc.text is what actually gets drawn; font/colour alone render
        // nothing. Leaving it unset is why the scale numbers were missing while
        // the ticks and bands - drawn with lv_draw_line/arc - came out fine.
        dsc.text = text;
        dsc.color = kQuiet;
        dsc.font = &lv_font_montserrat_14;
        dsc.align = LV_TEXT_ALIGN_CENTER;
        lv_area_t area;
        area.x1 = static_cast<lv_coord_t>(px(center_x) - px(18));
        area.y1 = static_cast<lv_coord_t>(px(center_y) - px(9));
        area.x2 = static_cast<lv_coord_t>(px(center_x) + px(18));
        area.y2 = static_cast<lv_coord_t>(px(center_y) + px(9));
        lv_draw_label(&layer, &dsc, &area);
    };

    // The temperature track runs 150 -> 30, which crosses 0. lv_draw_arc feeds
    // the angles straight into an angle mask that expects start < end, so a
    // wrapping range paints nothing at all - that is why the outer ring was
    // missing while every colour band (all inside 0..360) drew fine. Split the
    // wrap into two segments; the 0.1 degree seam at 3 o'clock is invisible.
    draw_band(temp_cy, temp_radius, temp_width, 150, 359.9, kGraphite);
    draw_band(temp_cy, temp_radius, temp_width, 0, 30, kGraphite);
    draw_band(temp_cy, temp_radius, temp_width, 176, 256, cold);
    draw_band(temp_cy, temp_radius, temp_width, 272, 300, mild);
    draw_band(temp_cy, temp_radius, temp_width, 310, 350, hot);

    // The bands used to be separated by bare track. lv_draw_arc has no
    // gradient, so the two seams are painted as short arcs whose colour is
    // interpolated step by step; at half a degree per step the banding is below
    // what the panel can show. This is one-off canvas work, not per-frame.
    const auto draw_gradient = [&](int center_y, int radius, int width,
                                   double start_deg, double end_deg,
                                   lv_color_t from, lv_color_t to) {
        constexpr double kStep = 0.5;
        for (double angle = start_deg; angle < end_deg; angle += kStep) {
            double next = angle + kStep * 1.5;  // overlap so steps join cleanly
            if (next > end_deg) next = end_deg;
            const float t = static_cast<float>((angle - start_deg) /
                                               (end_deg - start_deg));
            lv_draw_arc_dsc_t dsc;
            lv_draw_arc_dsc_init(&dsc);
            dsc.color = lv_color_mix(to, from,
                                     static_cast<std::uint8_t>(t * 255.0f));
            dsc.width = width;
            dsc.rounded = 0;
            dsc.opa = LV_OPA_COVER;
            dsc.center.x = static_cast<lv_coord_t>(temp_cx);
            dsc.center.y = static_cast<lv_coord_t>(center_y);
            dsc.radius = static_cast<std::uint16_t>(radius + width / 2);
            dsc.start_angle = angle;
            dsc.end_angle = next;
            lv_draw_arc(&layer, &dsc);
        }
    };

    draw_gradient(temp_cy, temp_radius, temp_width, 256, 272, cold, mild);
    draw_gradient(temp_cy, temp_radius, temp_width, 300, 310, mild, hot);

    draw_band(hum_cy, hum_radius, hum_width, 10, 170, kGraphite);
    draw_band(hum_cy, hum_radius, hum_width, 114, 170, hot);
    draw_band(hum_cy, hum_radius, hum_width, 58, 106, mild);
    draw_band(hum_cy, hum_radius, hum_width, 10, 50, cold);

    static const char *const temp_tick_text[10] = {"-30", "-20", "-10", "0",
                                                   "10",  "20",  "30",  "40",
                                                   "50",  "60"};
    for(int i = 0; i < 10; ++i) {
        const int value = kWeatherTempMinC + i * 10;
        const double angle = weather_temp_angle(value) * kPi / 180.0;
        const double cos_a = std::cos(angle);
        const double sin_a = std::sin(angle);
        const double inner = static_cast<double>(kWeatherTempRadius) + 8;
        const double outer = static_cast<double>(kWeatherTempRadius) + 16;
        draw_segment(static_cast<double>(kWeatherCenterX) + cos_a * inner,
                     static_cast<double>(kWeatherCenterX) + sin_a * inner,
                     static_cast<double>(kWeatherCenterX) + cos_a * outer,
                     static_cast<double>(kWeatherCenterX) + sin_a * outer,
                     kQuiet, px(1));
        draw_number(static_cast<double>(kWeatherCenterX) + cos_a * (outer + 9),
                    static_cast<double>(kWeatherCenterX) + sin_a * (outer + 9),
                    temp_tick_text[i]);
    }

    static const char *const hum_tick_text[6] = {"0", "20", "40",
                                                 "60", "80", "100"};
    for(int i = 0; i < 6; ++i) {
        const int percent = i * 20;
        const double angle = weather_humidity_angle(percent) * kPi / 180.0;
        const double cos_a = std::cos(angle);
        const double sin_a = std::sin(angle);
        const double inner = static_cast<double>(kWeatherHumRadius) + 7;
        const double outer = static_cast<double>(kWeatherHumRadius) + 13;
        draw_segment(static_cast<double>(kWeatherCenterX) + cos_a * inner,
                     static_cast<double>(kWeatherHumCenterY) + sin_a * inner,
                     static_cast<double>(kWeatherCenterX) + cos_a * outer,
                     static_cast<double>(kWeatherHumCenterY) + sin_a * outer,
                     kQuiet, px(1));
        draw_number(static_cast<double>(kWeatherCenterX) + cos_a * (outer + 8),
                    static_cast<double>(kWeatherHumCenterY) + sin_a * (outer + 8),
                    hum_tick_text[i]);
    }

    lv_canvas_finish_layer(canvas, &layer);
    lv_obj_clear_flag(canvas, LV_OBJ_FLAG_CLICKABLE);

    ui.weather_temp_marker = create_weather_marker(page, kWhite);
    ui.weather_humidity_marker = create_weather_marker(page, kWhite);

    // City at the top, where the eye lands first when the page appears. CJK
    // glyphs are already full-width, so the latin letter spacing used
    // elsewhere would push the characters apart; keep it at zero.
    ui.weather_city = make_label(page, &moto_font_cn_28, kSoft, "--");
    lv_obj_set_style_text_letter_space(ui.weather_city, 0, 0);
    lv_obj_align(ui.weather_city, LV_ALIGN_CENTER, 0, px(-101));

    // Condition and wind share one row: the phrase is the headline, the speed
    // sits beside it a size smaller. A flex row keeps the pair centred as the
    // phrase grows from "晴" to "雷阵雨".
    lv_obj_t *condition_row = lv_obj_create(page);
    lv_obj_remove_style_all(condition_row);
    lv_obj_clear_flag(condition_row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(condition_row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_all(condition_row, 0, 0);
    lv_obj_set_style_pad_column(condition_row, px(30), 0);
    lv_obj_set_flex_flow(condition_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(condition_row, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_align(condition_row, LV_ALIGN_CENTER, 0, px(-62));

    ui.weather_condition =
        make_label(condition_row, &moto_font_cn_28, kAmber, "--");
    lv_obj_set_style_text_letter_space(ui.weather_condition, 0, 0);

    ui.weather_wind =
        make_label(condition_row, &lv_font_montserrat_24, kSoft, "--");
    lv_obj_set_style_text_letter_space(ui.weather_wind, 0, 0);

    // Today's low and high flank the current reading at the condition's size,
    // so the three numbers read as one scale. 78 units each side is far enough
    // to separate them from the hero number without crowding the ring: wider
    // pushed them into the arc, tighter made the three numbers merge.
    ui.weather_temp_min =
        make_label(page, &lv_font_montserrat_28, kColdRead, "--");
    lv_obj_align(ui.weather_temp_min, LV_ALIGN_CENTER, px(-78), px(-14));

    ui.weather_temp_max =
        make_label(page, &lv_font_montserrat_28, kHotRead, "--");
    lv_obj_align(ui.weather_temp_max, LV_ALIGN_CENTER, px(78), px(-14));

    // The reading keeps the 48 px weight shared by the compass heading and the
    // altitude readout, so all three instruments read alike. The degree sign
    // rides along in the same face instead of a second label, which would have
    // to be repositioned every time -10 becomes 100.
    ui.weather_temperature = make_label(page, &lv_font_montserrat_48, kWhite,
                                        "--");
    lv_obj_align(ui.weather_temperature, LV_ALIGN_CENTER, 0, px(-14));

    ui.weather_humidity = make_label(page, &lv_font_montserrat_28, kSoft, "--");
    lv_obj_align(ui.weather_humidity, LV_ALIGN_CENTER, 0, px(58));

    // Staleness lives at the bottom, far from the numbers, so a confident
    // reading is never mistaken for a value that stopped updating hours ago.
    ui.weather_status = make_label(page, &moto_font_cn_16, kQuiet,
                                   "等待网络");
    lv_obj_set_style_text_letter_space(ui.weather_status, 0, 0);
    lv_obj_align(ui.weather_status, LV_ALIGN_BOTTOM_MID, 0, px(-30));

    place_weather_marker(ui.weather_temp_marker, kWeatherCenterX,
                         kWeatherTempRadius, weather_temp_angle(20));
    place_weather_marker(ui.weather_humidity_marker, kWeatherHumCenterY,
                         kWeatherHumRadius, weather_humidity_angle(45));

    // Same reason as the compass page: the canvas and the markers are
    // decoration and would otherwise swallow the swipe before ui.screen's
    // gesture handler ever sees it.
    const std::uint32_t child_count = lv_obj_get_child_count(page);
    for(std::uint32_t i = 0; i < child_count; ++i) {
        lv_obj_t *child = lv_obj_get_child(page, i);
        if(child == nullptr) continue;
        lv_obj_add_flag(child, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_remove_flag(child, LV_OBJ_FLAG_CLICKABLE);
    }
}

void create_compass_page() {
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_COMPASS];

    static void *dial_buffer = nullptr;
    if(dial_buffer == nullptr) {
        dial_buffer = lv_malloc(static_cast<std::size_t>(MOTO_UI_CANVAS_WIDTH) *
                                MOTO_UI_CANVAS_WIDTH * 2);
        if(dial_buffer == nullptr) return;
    }
    ui.compass_canvas = lv_canvas_create(page);
    lv_obj_set_pos(ui.compass_canvas, 0, 0);
    lv_canvas_set_buffer(ui.compass_canvas, dial_buffer, MOTO_UI_CANVAS_WIDTH,
                         MOTO_UI_CANVAS_WIDTH, LV_COLOR_FORMAT_RGB565);
    lv_obj_clear_flag(ui.compass_canvas, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(ui.compass_canvas, LV_OBJ_FLAG_GESTURE_BUBBLE);

    // Heading above the nose, speed below the tail. Both are painted onto the
    // airframe rather than onto the rotating card, which is what makes the
    // dial read as an instrument instead of a spinning chart.
    ui.compass_heading =
        make_label(page, &lv_font_montserrat_28, kWhite, "000°");
    lv_obj_align(ui.compass_heading, LV_ALIGN_CENTER, 0, px(-77));

    ui.compass_speed = make_label(page, &lv_font_montserrat_48, kWhite, "0");
    lv_obj_set_width(ui.compass_speed, px(80));
    lv_obj_set_style_text_align(ui.compass_speed, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_align(ui.compass_speed, LV_ALIGN_CENTER, px(-28), px(71));

    ui.compass_speed_unit =
        make_label(page, &lv_font_montserrat_20, kQuiet, "km/h");
    lv_obj_set_width(ui.compass_speed_unit, px(64));
    lv_obj_set_style_text_align(ui.compass_speed_unit, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_align(ui.compass_speed_unit, LV_ALIGN_CENTER, px(46), px(75));

    // Decoration must not swallow the pager's swipe.
    lv_obj_add_flag(ui.compass_heading, LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(ui.compass_speed, LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(ui.compass_speed_unit, LV_OBJ_FLAG_GESTURE_BUBBLE);

    draw_compass_dial(0.0);

    if(ui.compass_timer == nullptr) {
        ui.compass_timer = lv_timer_create(compass_tick, 50, nullptr);
    }
}


void create_music_page() {
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_MUSIC];
    ui.music_source = make_label(page, &moto_font_cn_16, kQuiet, "APPLE MUSIC");
    lv_obj_set_style_text_letter_space(ui.music_source, px(2), 0);
    lv_obj_align(ui.music_source, LV_ALIGN_TOP_MID, 0, px(37));

    ui.music_disc = lv_obj_create(page);
    lv_obj_set_size(ui.music_disc, px(104), px(104));
    lv_obj_align(ui.music_disc, LV_ALIGN_TOP_MID, 0, px(71));
    lv_obj_set_style_radius(ui.music_disc, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(ui.music_disc, kGraphite, 0);
    lv_obj_set_style_bg_opa(ui.music_disc, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(ui.music_disc, px(5), 0);
    lv_obj_set_style_border_color(ui.music_disc, kIce, 0);
    lv_obj_set_style_pad_all(ui.music_disc, 0, 0);
    lv_obj_t *core = lv_obj_create(ui.music_disc);
    lv_obj_set_size(core, px(30), px(30));
    lv_obj_center(core);
    lv_obj_set_style_radius(core, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(core, kBlack, 0);
    lv_obj_set_style_bg_opa(core, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(core, 0, 0);

    // Track titles and artist names arrive from the phone already localised, so
    // they need the full CJK face rather than the Latin instrument fonts.
    ui.music_title = make_label(page, &moto_font_cn_16, kWhite, "NIGHT RIDE");
    lv_obj_set_width(ui.music_title, px(260));
    lv_obj_set_style_text_align(ui.music_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(ui.music_title, LV_LABEL_LONG_DOT);
    lv_obj_align(ui.music_title, LV_ALIGN_TOP_MID, 0, px(190));
    ui.music_artist = make_label(page, &moto_font_cn_16, kQuiet, "手机正在播放");
    lv_obj_set_width(ui.music_artist, px(260));
    lv_obj_set_style_text_align(ui.music_artist, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(ui.music_artist, LV_LABEL_LONG_DOT);
    lv_obj_align(ui.music_artist, LV_ALIGN_TOP_MID, 0, px(216));

    static const char *labels[4] = {"<<", ">", ">>", "喜欢"};
    static const int positions[4][3] = {
        {72, 254, 54}, {153, 247, 62}, {234, 254, 54}, {147, 312, 66},
    };
    for(int i = 0; i < 4; ++i) {
        ui.music_buttons[i] = lv_button_create(page);
        lv_obj_set_size(ui.music_buttons[i], px(positions[i][2]),
                        px(i == 3 ? 28 : positions[i][2]));
        lv_obj_set_pos(ui.music_buttons[i], px(positions[i][0]),
                       px(positions[i][1]));
        lv_obj_set_style_radius(ui.music_buttons[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(ui.music_buttons[i], i == 1 ? kWhite : kGraphite, 0);
        lv_obj_set_style_bg_opa(ui.music_buttons[i], LV_OPA_COVER, 0);
        lv_obj_set_style_shadow_width(ui.music_buttons[i], 0, 0);
        lv_obj_set_style_border_width(ui.music_buttons[i], 0, 0);
        // Pin the pressed appearance to the idle appearance. The LVGL default
        // theme darkens and grows pressed buttons (recolor 35% + 3 px grow);
        // on the ESP32 PPA render path that pre-composited recolor painted as
        // a hard-edged yellow-green block over the round button. Identical
        // pressed styles remove the visual state difference by construction.
        lv_obj_set_style_bg_color(ui.music_buttons[i], i == 1 ? kWhite : kGraphite,
                                  LV_STATE_PRESSED);
        lv_obj_set_style_bg_opa(ui.music_buttons[i], LV_OPA_COVER,
                                LV_STATE_PRESSED);
        lv_obj_set_style_radius(ui.music_buttons[i], LV_RADIUS_CIRCLE,
                                LV_STATE_PRESSED);
        lv_obj_set_style_shadow_width(ui.music_buttons[i], 0, LV_STATE_PRESSED);
        lv_obj_set_style_border_width(ui.music_buttons[i], 0, LV_STATE_PRESSED);
        lv_obj_set_style_recolor_opa(ui.music_buttons[i], LV_OPA_TRANSP,
                                     LV_STATE_PRESSED);
        lv_obj_set_style_transform_width(ui.music_buttons[i], 0,
                                         LV_STATE_PRESSED);
        lv_obj_set_style_transform_height(ui.music_buttons[i], 0,
                                          LV_STATE_PRESSED);
        lv_obj_add_flag(ui.music_buttons[i], LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_add_event_cb(
            ui.music_buttons[i], music_button_event, LV_EVENT_CLICKED,
            reinterpret_cast<void *>(static_cast<std::intptr_t>(i)));
        ui.music_button_labels[i] = make_label(
            ui.music_buttons[i], i == 3 ? &moto_font_cn_16 : &lv_font_montserrat_20,
            i == 1 ? kBlack : kWhite, labels[i]);
        lv_obj_center(ui.music_button_labels[i]);
    }
}

void set_altitude_mode(bool enabled) {
    if(ui.altitude_group == nullptr || ui.altitude_mode == enabled) return;
    ui.altitude_mode = enabled;
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_MUSIC];
    const std::uint32_t count = lv_obj_get_child_count(page);
    for(std::uint32_t index = 0; index < count; ++index) {
        lv_obj_t *child =
            lv_obj_get_child(page, static_cast<int32_t>(index));
        const bool is_altitude = child == ui.altitude_group;
        if(is_altitude == enabled) {
            lv_obj_remove_flag(child, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(child, LV_OBJ_FLAG_HIDDEN);
        }
    }
    // Re-apply the LIKE-button visibility rule that the blanket reveal above
    // would otherwise undo.
    if(!enabled) update_music_view();
}

void create_altitude_view() {
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_MUSIC];
    ui.altitude_group = lv_obj_create(page);
    lv_obj_remove_style_all(ui.altitude_group);
    lv_obj_set_size(ui.altitude_group, MOTO_UI_CANVAS_WIDTH,
                    MOTO_UI_CANVAS_HEIGHT);
    lv_obj_set_pos(ui.altitude_group, 0, 0);
    lv_obj_remove_flag(ui.altitude_group, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(ui.altitude_group, LV_OBJ_FLAG_GESTURE_BUBBLE);

    lv_obj_t *title = make_label(ui.altitude_group, &moto_font_cn_16,
                                 kQuiet, "海拔");
    lv_obj_set_style_text_letter_space(title, 0, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, px(48));

    ui.altitude_value = make_label(ui.altitude_group, &lv_font_montserrat_48,
                                   kWhite, "--");
    lv_obj_align(ui.altitude_value, LV_ALIGN_CENTER, 0, px(-14));

    lv_obj_t *unit = make_label(ui.altitude_group, &lv_font_montserrat_20,
                                kQuiet, "m");
    lv_obj_set_style_text_letter_space(unit, px(2), 0);
    lv_obj_align(unit, LV_ALIGN_CENTER, 0, px(34));

    ui.altitude_totals = make_label(ui.altitude_group, &moto_font_cn_16,
                                    kQuiet, "上升 --  下降 --");
    lv_obj_set_style_text_letter_space(ui.altitude_totals, 0, 0);
    lv_obj_align(ui.altitude_totals, LV_ALIGN_BOTTOM_MID, 0, px(-49));

    lv_obj_add_flag(ui.altitude_group, LV_OBJ_FLAG_HIDDEN);
}

void update_altitude_view(const moto_ui_state_t *state) {
    char value[16];
    if(state->has_altitude) {
        std::snprintf(value, sizeof(value), "%d",
                      static_cast<int>(state->altitude_m));
    } else {
        std::snprintf(value, sizeof(value), "--");
    }
    lv_label_set_text(ui.altitude_value, value);
    char totals[40];
    if(state->has_altitude) {
        std::snprintf(totals, sizeof(totals), "上升 %u  下降 %u",
                      static_cast<unsigned>(state->ascent_m),
                      static_cast<unsigned>(state->descent_m));
    } else {
        std::snprintf(totals, sizeof(totals), "上升 --  下降 --");
    }
    lv_label_set_text(ui.altitude_totals, totals);
}

/* ---------------------------------------------------------------------- */
/* Connection setup page                                                   */
/* ---------------------------------------------------------------------- */

// Row meanings inside the shared list widget. The radio outcome is never
// encoded here; these only decide what a tap does.
enum : std::uint8_t {
    kRowOpenAp = 0,
    kRowRescanWifi,
    kRowForgetWifi,
    /* The screen's own advertising entry: informative, not tappable. */
    kRowLocalBle,
    kRowBlePeer,
    kRowRescanBle,
    kRowBleDisconnect,
};

struct ConnectRowData {
    const char *title = "";
    const char *meta = "";
    std::uint8_t action = kRowLocalBle;
    std::uint8_t index = 0;
};

const char *signal_word(std::int8_t rssi) {
    if(rssi >= -60) return "强";
    if(rssi >= -75) return "中";
    return "弱";
}

void connect_forward(moto_connect_action_t action, const char *ssid,
                     const char *password) {
    if(ui.connect_callback == nullptr) return;
    ui.connect_callback(action, ssid, password, ui.connect_callback_context);
}

void connect_update_tabs() {
    for(int i = 0; i < 2; ++i) {
        if(ui.connect_tabs[i] == nullptr) continue;
        const bool active = static_cast<int>(ui.connect_tab) == i;
        lv_obj_set_style_bg_color(ui.connect_tabs[i],
                                  active ? kWhite : kGraphite, 0);
        lv_obj_set_style_bg_opa(ui.connect_tabs[i], LV_OPA_COVER, 0);
        lv_obj_set_style_text_color(ui.connect_tab_labels[i],
                                    active ? kBlack : kSoft, 0);
    }
}

void connect_update_status() {
    if(ui.connect_status == nullptr) return;
    const bool wifi_tab = ui.connect_tab == 0;
    const moto_ui_link_state_t state =
        wifi_tab ? ui.connect_state.wifi_state : ui.connect_state.ble_state;
    const char *text = wifi_tab ? ui.connect_wifi_detail : ui.connect_ble_detail;
    lv_label_set_text(ui.connect_status,
                      text != nullptr && text[0] != '\0' ? text : "--");
    lv_color_t color = kQuiet;
    if(state == MOTO_UI_LINK_READY) {
        color = kGreen;
    } else if(state == MOTO_UI_LINK_WORKING) {
        color = kAmber;
    } else if(state == MOTO_UI_LINK_FAILED) {
        color = kRed;
    }
    lv_obj_set_style_text_color(ui.connect_status, color, 0);
}

// Rebuilds the row *text*, never the row objects: a scan result arrives every
// few seconds and the render task must not churn LVGL allocations while the
// frame timer is running.
void connect_apply_rows() {
    if(ui.connect_list == nullptr) return;

    ConnectRowData rows[kConnectRowCapacity];
    int count = 0;

    if(ui.connect_tab == 0) {
        for(int i = 0;
            i < static_cast<int>(ui.wifi_list.count) && count < kConnectRowCapacity;
            ++i) {
            const moto_ui_wifi_entry_t &entry = ui.wifi_list.entries[i];
            rows[count].title = entry.ssid;
            rows[count].action = kRowOpenAp;
            rows[count].index = static_cast<std::uint8_t>(i);
            const bool joined =
                ui.connect_state.wifi_state == MOTO_UI_LINK_READY &&
                std::strcmp(ui.connect_ssid_text, entry.ssid) == 0;
            if(joined) {
                std::snprintf(ui.connect_row_meta_text[count],
                              sizeof(ui.connect_row_meta_text[count]),
                              "已连接");
            } else {
                std::snprintf(ui.connect_row_meta_text[count],
                              sizeof(ui.connect_row_meta_text[count]),
                              entry.secure ? "%s 锁" : "%s 开放",
                              signal_word(entry.rssi));
            }
            rows[count].meta = ui.connect_row_meta_text[count];
            ++count;
        }
        if(count < kConnectRowCapacity) {
            // An empty list must still explain itself: the rescan row is the
            // only tappable thing on the page at that point.
            if(count == 0 && !ui.wifi_list.scanning) {
                rows[count].title = "未发现网络 · 点此扫描";
            } else {
                rows[count].title = ui.wifi_list.scanning ? "正在扫描…" : "重新扫描";
            }
            rows[count].meta = "";
            rows[count].action = kRowRescanWifi;
            ++count;
        }
        // Offered whenever a name is known, not only while joined. The case
        // that needs it most is the opposite one: the saved hotspot is gone
        // (or off), so every boot burns its retry budget on a name that no
        // longer exists, and hiding the button there left no way out.
        if(count < kConnectRowCapacity && ui.connect_ssid_text[0] != '\0') {
            rows[count].title =
                ui.connect_state.wifi_state == MOTO_UI_LINK_READY
                    ? "忘记此网络"
                    : "忘记已保存的网络";
            rows[count].meta = "";
            rows[count].action = kRowForgetWifi;
            ++count;
        }
    } else {
        // The local entry doubles as the answer to "why can't my phone find
        // it": it shows the advertisement name and whether a peer is attached.
        std::snprintf(ui.connect_row_title_text[count],
                      sizeof(ui.connect_row_title_text[count]), "%s",
                      ui.connect_ble_name[0] != '\0' ? ui.connect_ble_name
                                                     : "MOTO GPS");
        std::snprintf(ui.connect_row_meta_text[count],
                      sizeof(ui.connect_row_meta_text[count]), "%s",
                      ui.connect_state.ble_state == MOTO_UI_LINK_READY
                          ? "已连接"
                          : "广播中");
        rows[count].title = ui.connect_row_title_text[count];
        rows[count].meta = ui.connect_row_meta_text[count];
        rows[count].action = kRowLocalBle;
        ++count;

        for(int i = 0;
            i < static_cast<int>(ui.ble_list.count) && count < kConnectRowCapacity;
            ++i) {
            const moto_ui_ble_entry_t &entry = ui.ble_list.entries[i];
            rows[count].title = entry.name;
            rows[count].action = kRowBlePeer;
            std::snprintf(ui.connect_row_meta_text[count],
                          sizeof(ui.connect_row_meta_text[count]), "%d",
                          static_cast<int>(entry.rssi));
            rows[count].meta = ui.connect_row_meta_text[count];
            ++count;
        }
        if(count < kConnectRowCapacity) {
            rows[count].title = ui.ble_list.scanning ? "正在扫描…" : "重新扫描";
            rows[count].meta = "";
            rows[count].action = kRowRescanBle;
            ++count;
        }
        if(count < kConnectRowCapacity &&
           ui.connect_state.ble_state == MOTO_UI_LINK_READY) {
            rows[count].title = "断开手机";
            rows[count].meta = "";
            rows[count].action = kRowBleDisconnect;
            ++count;
        }
    }

    ui.connect_row_count = static_cast<std::uint8_t>(count);
    const int step = px(kConnectRowHeight + kConnectRowGap);
    for(int i = 0; i < kConnectRowCapacity; ++i) {
        if(i >= count) {
            if(ui.connect_rows[i] != nullptr) {
                lv_obj_add_flag(ui.connect_rows[i], LV_OBJ_FLAG_HIDDEN);
            }
            continue;
        }
        lv_obj_remove_flag(ui.connect_rows[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_y(ui.connect_rows[i], i * step);
        lv_label_set_text(ui.connect_row_title[i], rows[i].title);
        lv_label_set_text(ui.connect_row_meta[i], rows[i].meta);
        ui.connect_row_action[i] = rows[i].action;
        ui.connect_row_index[i] = rows[i].index;
        // Informational rows stay visible but drop the pressed affordance.
        const bool tappable = rows[i].action == kRowOpenAp ||
                              rows[i].action == kRowRescanWifi ||
                              rows[i].action == kRowForgetWifi ||
                              rows[i].action == kRowRescanBle ||
                              rows[i].action == kRowBleDisconnect;
        if(tappable) {
            lv_obj_add_flag(ui.connect_rows[i], LV_OBJ_FLAG_CLICKABLE);
        } else {
            lv_obj_remove_flag(ui.connect_rows[i], LV_OBJ_FLAG_CLICKABLE);
        }
        lv_obj_set_style_bg_opa(ui.connect_rows[i],
                                tappable ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    }
}

void keyboard_refresh_value() {
    if(ui.keyboard_value == nullptr) return;
    const std::size_t length = std::strlen(ui.passphrase);
    if(ui.keyboard_caption != nullptr) {
        if(length == 0) {
            std::snprintf(ui.keyboard_caption_text,
                          sizeof(ui.keyboard_caption_text), "输入密码");
        } else {
            std::snprintf(ui.keyboard_caption_text,
                          sizeof(ui.keyboard_caption_text), "输入密码 · %u 位",
                          static_cast<unsigned>(length));
        }
        lv_label_set_text(ui.keyboard_caption, ui.keyboard_caption_text);
        // WPA needs at least eight characters; anything shorter can never join,
        // so say it before the radio burns a handshake on it.
        lv_obj_set_style_text_color(ui.keyboard_caption,
                                    (length > 0 && length < 8) ? kRed : kQuiet, 0);
    }
    if(length == 0) {
        lv_label_set_text(ui.keyboard_value, "输入密码");
        lv_obj_set_style_text_color(ui.keyboard_value, kQuiet, 0);
        return;
    }
    lv_obj_set_style_text_color(ui.keyboard_value, kAmber, 0);
    // The circle has room for about eighteen glyphs; show the tail so the
    // characters just typed are always the ones under the eye.
    constexpr std::size_t kVisible = 18;
    const char *shown = length > kVisible ? ui.passphrase + (length - kVisible)
                                          : ui.passphrase;
    lv_label_set_text(ui.keyboard_value, shown);
}

// Rebuild the labels of the existing key objects. Both panels are created
// once; switching case or symbol page only rewrites the two-byte buffer each
// key already owns, so the render task never allocates or deletes a widget.
void keyboard_apply_layout() {
    const bool alpha = ui.keyboard_mode <= 1;
    const bool upper = ui.keyboard_mode == 1;
    const bool symbol_page_b = ui.keyboard_mode == 3;

    for(int i = 0; i < 2; ++i) {
        if(ui.keyboard_panel[i] == nullptr) continue;
        if((i == 0) == alpha) {
            lv_obj_remove_flag(ui.keyboard_panel[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(ui.keyboard_panel[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    const int panel = alpha ? 0 : 1;
    const char *const *rows =
        alpha ? kAlphaRows : (symbol_page_b ? kSymbolRowsB : kSymbolRowsA);
    for(int row = 0; row < kKeyRows; ++row) {
        for(int column = 0; column < kKeyColumns; ++column) {
            const int index =
                ui.panel_key_base[panel] + row * kKeyColumns + column;
            if(index >= static_cast<int>(ui.key_count)) continue;
            ConnectKey &key = ui.keys[index];
            if(key.action != kKeyInsert || key.text == nullptr) continue;
            char value = rows[row][column];
            if(alpha && upper && value >= 'a' && value <= 'z') {
                value = static_cast<char>(
                    std::toupper(static_cast<unsigned char>(value)));
            }
            key.text[0] = value;
            key.text[1] = '\0';
            // text and label are changed together, never one without the other.
            lv_label_set_text(key.label, key.text);
        }
    }

    for(int i = 0; i < 2; ++i) {
        const int index = ui.shift_key_index[i];
        if(index >= static_cast<int>(ui.key_count)) continue;
        const char *label = i == 0 ? (upper ? "小写" : "大写")
                                   : (symbol_page_b ? "符号" : "符号2");
        lv_label_set_text(ui.keys[index].label, label);
    }
}

void keyboard_set_mode(std::uint8_t mode) {
    ui.keyboard_mode = mode;
    keyboard_apply_layout();
}

void keyboard_close() {
    if(ui.keyboard == nullptr) return;
    lv_obj_add_flag(ui.keyboard, LV_OBJ_FLAG_HIDDEN);
    ui.passphrase[0] = '\0';
    ui.pending_ssid[0] = '\0';
    reveal_page_dots();
}

void keyboard_open(const char *ssid) {
    if(ui.keyboard == nullptr) return;
    std::snprintf(ui.pending_ssid, sizeof(ui.pending_ssid), "%s",
                  ssid != nullptr ? ssid : "");
    ui.passphrase[0] = '\0';
    lv_label_set_text(ui.keyboard_ssid, ui.pending_ssid);
    keyboard_refresh_value();
    keyboard_set_mode(0);
    lv_obj_remove_flag(ui.keyboard, LV_OBJ_FLAG_HIDDEN);
    // The page dots sit above the overlay in z-order; hiding them keeps the
    // keyboard uncluttered for the whole time it is open.
    hide_page_dots(nullptr);
}

void keyboard_submit() {
    moto_connect_action_t action = MOTO_CONNECT_WIFI_CONNECT;
    const char *ssid = ui.pending_ssid;
    const char *password = ui.passphrase;
    // WPA passphrases run from eight to sixty-three characters. A shorter one
    // cannot possibly join, so refuse it here: sending it would cost a full
    // four-way handshake and one unit of the retry budget, and the failure
    // would surface as "authentication failed", pointing the rider at the
    // wrong thing. The caption stays red until the next keystroke rebuilds it.
    const std::size_t typed = std::strlen(ui.passphrase);
    if(typed < 8) {
        if(ui.keyboard_caption != nullptr) {
            std::snprintf(ui.keyboard_caption_text,
                          sizeof(ui.keyboard_caption_text), "密码不足 8 位");
            lv_label_set_text(ui.keyboard_caption, ui.keyboard_caption_text);
            lv_obj_set_style_text_color(ui.keyboard_caption, kRed, 0);
        }
        return;
    }
    // Copy both out of the overlay state before it is cleared.
    char ssid_copy[MOTO_UI_WIFI_SSID_CAPACITY];
    char password_copy[MOTO_UI_PASSPHRASE_CAPACITY];
    std::snprintf(ssid_copy, sizeof(ssid_copy), "%s", ssid);
    std::snprintf(password_copy, sizeof(password_copy), "%s", password);
    keyboard_close();
    if(ui.connect_status != nullptr) {
        lv_label_set_text(ui.connect_status, "正在连接…");
        lv_obj_set_style_text_color(ui.connect_status, kAmber, 0);
    }
    connect_forward(action, ssid_copy, password_copy);
}

void keyboard_key_event(lv_event_t *event) {
    const auto index = static_cast<int>(
        reinterpret_cast<std::intptr_t>(lv_event_get_user_data(event)));
    if(index < 0 || index >= static_cast<int>(ui.key_count)) return;
    const ConnectKey &key = ui.keys[index];
    switch(key.action) {
        case kKeyInsert: {
            const std::size_t length = std::strlen(ui.passphrase);
            if(length + 1 < sizeof(ui.passphrase)) {
                ui.passphrase[length] = key.text != nullptr ? key.text[0] : '\0';
                ui.passphrase[length + 1] = '\0';
            }
            break;
        }
        case kKeyCancel:
            keyboard_close();
            return;
        case kKeyMode:
            // Alpha <-> symbols. Returning from symbols always starts lowercase.
            keyboard_set_mode(ui.keyboard_mode <= 1 ? 2 : 0);
            return;
        case kKeyShift:
            // Alpha: lower <-> upper. Symbols: set A <-> set B.
            if(ui.keyboard_mode == 0) keyboard_set_mode(1);
            else if(ui.keyboard_mode == 1) keyboard_set_mode(0);
            else if(ui.keyboard_mode == 2) keyboard_set_mode(3);
            else keyboard_set_mode(2);
            return;
        case kKeySpace: {
            const std::size_t length = std::strlen(ui.passphrase);
            if(length + 1 < sizeof(ui.passphrase)) {
                ui.passphrase[length] = ' ';
                ui.passphrase[length + 1] = '\0';
            }
            break;
        }
        case kKeyBackspace: {
            const std::size_t length = std::strlen(ui.passphrase);
            if(length > 0) ui.passphrase[length - 1] = '\0';
            break;
        }
        case kKeyClear:
            ui.passphrase[0] = '\0';
            break;
        case kKeySubmit:
            keyboard_submit();
            return;
        default:
            break;
    }
    keyboard_refresh_value();
}

void connect_row_event(lv_event_t *event) {
    const auto index = static_cast<int>(
        reinterpret_cast<std::intptr_t>(lv_event_get_user_data(event)));
    if(index < 0 || index >= static_cast<int>(ui.connect_row_count)) return;

    switch(ui.connect_row_action[index]) {
        case kRowOpenAp: {
            const auto entry = ui.connect_row_index[index];
            if(entry < ui.wifi_list.count) {
                const moto_ui_wifi_entry_t &ap = ui.wifi_list.entries[entry];
                if(ap.secure == 0) {
                    // No passphrase to type: join straight away. Bouncing an
                    // open network through the keyboard was the one step that
                    // made "tap anything in range" feel broken.
                    if(ui.connect_status != nullptr) {
                        lv_label_set_text(ui.connect_status, "正在连接…");
                        lv_obj_set_style_text_color(ui.connect_status, kAmber, 0);
                    }
                    connect_forward(MOTO_CONNECT_WIFI_CONNECT, ap.ssid, "");
                } else {
                    keyboard_open(ap.ssid);
                }
            }
            break;
        }
        case kRowRescanWifi:
            connect_forward(MOTO_CONNECT_SCAN_WIFI, nullptr, nullptr);
            break;
        case kRowForgetWifi:
            connect_forward(MOTO_CONNECT_WIFI_FORGET, nullptr, nullptr);
            break;
        case kRowRescanBle:
            connect_forward(MOTO_CONNECT_SCAN_BLE, nullptr, nullptr);
            break;
        case kRowBleDisconnect:
            connect_forward(MOTO_CONNECT_BLE_DISCONNECT, nullptr, nullptr);
            break;
        default:
            // A scanned advertiser or the local advertising entry: nothing to
            // do, and the iPhone cannot be connected from this side anyway.
            break;
    }
}

void connect_tab_event(lv_event_t *event) {
    const auto index = static_cast<int>(
        reinterpret_cast<std::intptr_t>(lv_event_get_user_data(event)));
    if(index < 0 || index > 1) return;
    ui.connect_tab = static_cast<std::uint8_t>(index);
    connect_update_tabs();
    connect_apply_rows();
    connect_update_status();
}

void add_key(lv_obj_t *parent, int x, int y, int width, int height,
             const char *text, std::uint8_t action) {
    if(ui.key_count >= kKeysPerPanel * 2) return;
    ConnectKey &key = ui.keys[ui.key_count];
    key.button = lv_button_create(parent);
    lv_obj_set_size(key.button, px(width), px(height));
    lv_obj_set_pos(key.button, px(x), px(y));
    lv_obj_set_style_radius(key.button, px(8), 0);
    lv_obj_set_style_bg_color(key.button,
                              action == kKeyInsert ? kGraphite : kSoft, 0);
    lv_obj_set_style_bg_opa(key.button, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(key.button, 0, 0);
    lv_obj_set_style_shadow_width(key.button, 0, 0);
    lv_obj_set_style_bg_color(key.button, kWhite, LV_STATE_PRESSED);

    if(action == kKeyInsert && text != nullptr) {
        ui.key_text[ui.key_count][0] = text[0];
        ui.key_text[ui.key_count][1] = '\0';
        key.text = ui.key_text[ui.key_count];
    } else {
        key.text = nullptr;
    }
    key.action = action;

    key.label = make_label(key.button, &moto_font_cn_16,
                           action == kKeyInsert ? kWhite : kBlack,
                           text != nullptr ? text : "");
    lv_obj_set_style_text_letter_space(key.label, 0, 0);
    lv_obj_center(key.label);

    // PRESSED, not CLICKED: LVGL only fires CLICKED when the finger lifts on
    // the very same object within ten pixels of where it landed. On a 466 px
    // circle a ten-column QWERTY gives each key about thirty-five physical
    // pixels, far narrower than a fingertip, so a normal tap drifts off the key
    // and the whole press is discarded. Typing thirteen characters then lost
    // four of them, which reached the router as a nine-character passphrase and
    // failed as reason 15. Pressing on contact matches how phone keyboards
    // behave and makes every deliberate touch count exactly once.
    lv_obj_add_event_cb(key.button, keyboard_key_event, LV_EVENT_PRESSED,
                        reinterpret_cast<void *>(
                            static_cast<std::intptr_t>(ui.key_count)));
    ++ui.key_count;
}

void build_key_panel(lv_obj_t *panel, int panel_index,
                     const char *const rows[kKeyRows], bool numeric) {
    ui.panel_key_base[panel_index] = ui.key_count;
    // Wider and taller than before: thirty-one logical pixels is about forty
    // physical ones on this panel, which is the first size a fingertip can
    // actually hit without clipping a neighbour. Ten columns of 31 plus nine
    // gaps of 2 still fit the 360 px canvas with room on both sides.
    constexpr int kKeyWidth = 31;
    constexpr int kKeyHeight = 36;
    constexpr int kKeyGap = 2;
    constexpr int kKeyRowGap = 4;
    constexpr int kRowWidth = kKeyColumns * kKeyWidth +
                              (kKeyColumns - 1) * kKeyGap;
    constexpr int kLeft = (360 - kRowWidth) / 2;

    for(int row = 0; row < kKeyRows; ++row) {
        const char *characters = rows[row];
        for(int column = 0; column < kKeyColumns; ++column) {
            const char character = characters[column];
            if(character == '\0') break;
            char single[2] = {character, '\0'};
            add_key(panel, kLeft + column * (kKeyWidth + kKeyGap),
                    row * (kKeyHeight + kKeyRowGap), kKeyWidth, kKeyHeight,
                    single, kKeyInsert);
        }
    }

    // The command row closes the keyboard: leave, switch layout, Shift,
    // clear, backspace and submit. Six equal keys still fit the 360 px canvas.
    // Clear took the place of Space: a WPA passphrase almost never contains a
    // space, while a slip onto a neighbouring key is common at this key size,
    // and backspacing one character at a time leaves the buffer misaligned in
    // ways the eye cannot catch. One tap returns to empty and can be retyped
    // from the start.
    static const char *const kLabels[6] = {"取消", "ABC", "大写",
                                           "清空", "退格", "连接"};
    constexpr int kCommandWidth = 54;
    constexpr int kCommandGap = 4;
    constexpr int kCommandLeft =
        (360 - (6 * kCommandWidth + 5 * kCommandGap)) / 2;
    constexpr int kCommandY = kKeyRows * (kKeyHeight + kKeyRowGap) + 8;
    constexpr std::uint8_t kActions[6] = {kKeyCancel, kKeyMode, kKeyShift,
                                          kKeyClear, kKeyBackspace, kKeySubmit};
    for(int i = 0; i < 6; ++i) {
        const char *label = kLabels[i];
        if(i == 1) label = numeric ? "ABC" : "123";
        if(i == 2) label = numeric ? "符号2" : "大写";
        const int index = ui.key_count;
        add_key(panel, kCommandLeft + i * (kCommandWidth + kCommandGap),
                kCommandY, kCommandWidth, kKeyHeight, label, kActions[i]);
        if(kActions[i] == kKeyShift) ui.shift_key_index[panel_index] = index;
    }
}

void create_keyboard(lv_obj_t *page) {
    ui.keyboard = lv_obj_create(page);
    lv_obj_remove_style_all(ui.keyboard);
    lv_obj_set_size(ui.keyboard, MOTO_UI_CANVAS_WIDTH, MOTO_UI_CANVAS_HEIGHT);
    lv_obj_set_pos(ui.keyboard, 0, 0);
    lv_obj_remove_flag(ui.keyboard, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(ui.keyboard, kBlack, 0);
    lv_obj_set_style_bg_opa(ui.keyboard, LV_OPA_COVER, 0);
    lv_obj_add_flag(ui.keyboard, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(ui.keyboard, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *caption = make_label(ui.keyboard, &moto_font_cn_16, kQuiet,
                                   "输入密码");
    lv_obj_set_style_text_letter_space(caption, 0, 0);
    lv_obj_align(caption, LV_ALIGN_TOP_MID, 0, px(24));
    ui.keyboard_caption = caption;

    ui.keyboard_ssid = make_label(ui.keyboard, &moto_font_cn_16, kWhite, "");
    lv_obj_set_style_text_letter_space(ui.keyboard_ssid, 0, 0);
    lv_obj_set_width(ui.keyboard_ssid, px(260));
    lv_obj_set_style_text_align(ui.keyboard_ssid, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(ui.keyboard_ssid, LV_LABEL_LONG_DOT);
    lv_obj_align(ui.keyboard_ssid, LV_ALIGN_TOP_MID, 0, px(46));

    ui.keyboard_value = make_label(ui.keyboard, &moto_font_cn_16, kQuiet,
                                   "输入密码");
    lv_obj_set_style_text_letter_space(ui.keyboard_value, 0, 0);
    lv_obj_set_width(ui.keyboard_value, px(260));
    lv_obj_set_style_text_align(ui.keyboard_value, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(ui.keyboard_value, LV_LABEL_LONG_CLIP);
    lv_obj_align(ui.keyboard_value, LV_ALIGN_TOP_MID, 0, px(74));

    for(int i = 0; i < 2; ++i) {
        ui.keyboard_panel[i] = lv_obj_create(ui.keyboard);
        lv_obj_remove_style_all(ui.keyboard_panel[i]);
        lv_obj_set_size(ui.keyboard_panel[i], MOTO_UI_CANVAS_WIDTH,
                        px(172));
        lv_obj_set_pos(ui.keyboard_panel[i], 0, px(100));
        lv_obj_remove_flag(ui.keyboard_panel[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(ui.keyboard_panel[i], LV_OBJ_FLAG_CLICKABLE);
        build_key_panel(ui.keyboard_panel[i], i,
                        i == 0 ? kAlphaRows : kSymbolRowsA, i != 0);
        if(i != 0) lv_obj_add_flag(ui.keyboard_panel[i], LV_OBJ_FLAG_HIDDEN);
    }
}

void create_connect_page() {
    lv_obj_t *page = ui.pages[MOTO_UI_PAGE_CONNECT];

    lv_obj_t *title = make_label(page, &moto_font_cn_16, kQuiet, "连接");
    lv_obj_set_style_text_letter_space(title, 0, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, px(28));

    ui.connect_status = make_label(page, &moto_font_cn_16, kAmber, "选择网络");
    lv_obj_set_style_text_letter_space(ui.connect_status, 0, 0);
    lv_obj_set_width(ui.connect_status, px(272));
    lv_obj_set_style_text_align(ui.connect_status, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(ui.connect_status, LV_LABEL_LONG_DOT);
    lv_obj_align(ui.connect_status, LV_ALIGN_TOP_MID, 0, px(52));

    static const char *const kTabNames[2] = {"WiFi", "蓝牙"};
    constexpr int kTabWidth = 70;
    constexpr int kTabGap = 6;
    constexpr int kTabLeft = (360 - (2 * kTabWidth + kTabGap)) / 2;
    for(int i = 0; i < 2; ++i) {
        ui.connect_tabs[i] = lv_button_create(page);
        lv_obj_set_size(ui.connect_tabs[i], px(kTabWidth), px(28));
        lv_obj_set_pos(ui.connect_tabs[i],
                       px(kTabLeft + i * (kTabWidth + kTabGap)), px(78));
        lv_obj_set_style_radius(ui.connect_tabs[i], px(14), 0);
        lv_obj_set_style_border_width(ui.connect_tabs[i], 0, 0);
        lv_obj_set_style_shadow_width(ui.connect_tabs[i], 0, 0);
        lv_obj_set_style_pad_all(ui.connect_tabs[i], 0, 0);
        ui.connect_tab_labels[i] =
            make_label(ui.connect_tabs[i], &moto_font_cn_16, kSoft,
                       kTabNames[i]);
        lv_obj_set_style_text_letter_space(ui.connect_tab_labels[i], 0, 0);
        lv_obj_center(ui.connect_tab_labels[i]);
        lv_obj_add_event_cb(ui.connect_tabs[i], connect_tab_event,
                            LV_EVENT_CLICKED,
                            reinterpret_cast<void *>(
                                static_cast<std::intptr_t>(i)));
    }

    // Vertical scroll only: a horizontal drag inside the list must not be
    // mistaken for a page swipe, and a vertical drag must not turn the page.
    ui.connect_list = lv_obj_create(page);
    lv_obj_remove_style_all(ui.connect_list);
    lv_obj_set_size(ui.connect_list, px(280), px(176));
    lv_obj_set_pos(ui.connect_list, px(40), px(114));
    lv_obj_add_flag(ui.connect_list, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(ui.connect_list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(ui.connect_list, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_pad_all(ui.connect_list, 0, 0);

    for(int i = 0; i < kConnectRowCapacity; ++i) {
        lv_obj_t *row = lv_button_create(ui.connect_list);
        lv_obj_set_size(row, px(244), px(kConnectRowHeight));
        lv_obj_set_pos(row, px(18), 0);
        lv_obj_set_style_radius(row, px(12), 0);
        lv_obj_set_style_bg_color(row, kGraphite, 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_shadow_width(row, 0, 0);
        lv_obj_set_style_pad_all(row, 0, 0);
        lv_obj_add_flag(row, LV_OBJ_FLAG_HIDDEN);
        ui.connect_rows[i] = row;

        ui.connect_row_title[i] = make_label(row, &moto_font_cn_16, kWhite, "");
        lv_obj_set_style_text_letter_space(ui.connect_row_title[i], 0, 0);
        lv_obj_set_width(ui.connect_row_title[i], px(150));
        lv_label_set_long_mode(ui.connect_row_title[i], LV_LABEL_LONG_DOT);
        lv_obj_align(ui.connect_row_title[i], LV_ALIGN_LEFT_MID, px(12), 0);

        ui.connect_row_meta[i] = make_label(row, &moto_font_cn_16, kQuiet, "");
        lv_obj_set_style_text_letter_space(ui.connect_row_meta[i], 0, 0);
        lv_obj_set_width(ui.connect_row_meta[i], px(64));
        lv_obj_set_style_text_align(ui.connect_row_meta[i],
                                    LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_align(ui.connect_row_meta[i], LV_ALIGN_RIGHT_MID, px(-10), 0);

        lv_obj_add_event_cb(row, connect_row_event, LV_EVENT_CLICKED,
                            reinterpret_cast<void *>(
                                static_cast<std::intptr_t>(i)));
    }

    create_keyboard(page);
    connect_update_tabs();
    connect_update_status();
    connect_apply_rows();
}

extern "C" void moto_nav_ui_set_connect_callback(
    moto_connect_callback_t callback, void *context) {
    ui.connect_callback = callback;
    ui.connect_callback_context = context;
}

extern "C" void moto_nav_ui_set_wifi_link(moto_ui_link_state_t state,
                                          const char *ssid,
                                          const char *detail) {
    copy_text(ui.connect_ssid_text, sizeof(ui.connect_ssid_text), ssid, "");
    copy_text(ui.connect_wifi_detail, sizeof(ui.connect_wifi_detail), detail,
              "");
    ui.connect_state.wifi_state = state;
    connect_update_status();
    if(ui.connect_tab == 0) connect_apply_rows();
}

extern "C" void moto_nav_ui_set_ble_link(moto_ui_link_state_t state,
                                         const char *name,
                                         const char *detail) {
    copy_text(ui.connect_ble_name, sizeof(ui.connect_ble_name), name,
              "MOTO GPS");
    copy_text(ui.connect_ble_detail, sizeof(ui.connect_ble_detail), detail, "");
    ui.connect_state.ble_state = state;
    connect_update_status();
    if(ui.connect_tab == 1) connect_apply_rows();
}

extern "C" void moto_nav_ui_set_wifi_list(const moto_ui_wifi_list_t *list) {
    if(list == nullptr) return;
    ui.wifi_list = *list;
    if(ui.connect_tab == 0) connect_apply_rows();
}

extern "C" void moto_nav_ui_set_ble_list(const moto_ui_ble_list_t *list) {
    if(list == nullptr) return;
    ui.ble_list = *list;
    if(ui.connect_tab == 1) connect_apply_rows();
}

void set_boot_content_opacity(void *object, int32_t opacity) {
    lv_obj_set_style_opa(static_cast<lv_obj_t *>(object), opacity, 0);
}

}  // namespace

extern "C" void moto_nav_ui_show_boot_screen(void) {
    /* This entry point is also used while the full UI is live. Delete every
       timer that retains widget pointers before reset_ui_state() and
       lv_obj_clean() invalidate the tree. */
    if(ui.page_dots_timer != nullptr) {
        lv_timer_delete(ui.page_dots_timer);
        ui.page_dots_timer = nullptr;
    }
    if(ui.nav_route_motion_timer != nullptr) {
        lv_timer_delete(ui.nav_route_motion_timer);
        ui.nav_route_motion_timer = nullptr;
    }
    if(ui.nav_lifecycle_timer != nullptr) {
        lv_timer_delete(ui.nav_lifecycle_timer);
        ui.nav_lifecycle_timer = nullptr;
    }
    if(ui.nav_success_timer != nullptr) {
        lv_timer_delete(ui.nav_success_timer);
        ui.nav_success_timer = nullptr;
    }
    reset_ui_state();
    ui.screen = lv_screen_active();
    lv_obj_clean(ui.screen);
    lv_obj_remove_flag(ui.screen, LV_OBJ_FLAG_SCROLLABLE);
    const lv_color_t boot_black = LV_COLOR_MAKE(0x00, 0x00, 0x00);
    const lv_color_t boot_white = LV_COLOR_MAKE(0xFF, 0xFF, 0xFF);
    lv_obj_set_style_bg_color(ui.screen, boot_black, 0);
    lv_obj_set_style_bg_opa(ui.screen, LV_OPA_COVER, 0);

    // Keep the AMOLED background truly black and animate only the white mark.
    // A single opacity animation with a delayed reverse is cheaper than
    // per-letter animation and fits inside the existing 1.25 s boot cadence.
    lv_obj_t *content = make_layer(ui.screen);
    lv_obj_set_style_opa(content, LV_OPA_TRANSP, 0);

    lv_obj_t *moto = make_label(content, &lv_font_montserrat_48,
                                boot_white, "MOTO");
    lv_obj_set_style_text_letter_space(moto, px(4), 0);
    lv_obj_set_style_text_outline_stroke_color(moto, boot_white, 0);
    lv_obj_set_style_text_outline_stroke_width(moto, px(2), 0);
    lv_obj_set_style_text_outline_stroke_opa(moto, LV_OPA_COVER, 0);
    lv_obj_set_style_transform_scale_x(moto, 340, 0);
    lv_obj_set_style_transform_scale_y(moto, 340, 0);
    lv_obj_align(moto, LV_ALIGN_CENTER, 0, px(-37));

    lv_obj_t *gps = make_label(content, &lv_font_montserrat_48,
                               boot_white, "GPS");
    lv_obj_set_style_text_letter_space(gps, px(10), 0);
    lv_obj_set_style_text_outline_stroke_color(gps, boot_white, 0);
    lv_obj_set_style_text_outline_stroke_width(gps, px(2), 0);
    lv_obj_set_style_text_outline_stroke_opa(gps, LV_OPA_COVER, 0);
    lv_obj_set_style_transform_scale_x(gps, 340, 0);
    lv_obj_set_style_transform_scale_y(gps, 340, 0);
    lv_obj_align(gps, LV_ALIGN_CENTER, 0, px(35));

    // One deliberate signature: a road-like diagonal cut through two solid
    // white velocity bars. No grey, colour or decorative loading spinner.
    for(int i = 0; i < 2; ++i) {
        lv_obj_t *bar = lv_obj_create(content);
        lv_obj_remove_style_all(bar);
        lv_obj_set_size(bar, px(i == 0 ? 56 : 38), px(5));
        lv_obj_set_pos(bar, px(i == 0 ? 73 : 250), px(i == 0 ? 259 : 94));
        lv_obj_set_style_bg_color(bar, boot_white, 0);
        lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
        lv_obj_set_style_transform_rotation(bar, -120, 0);
    }

    lv_anim_t fade;
    lv_anim_init(&fade);
    lv_anim_set_var(&fade, content);
    lv_anim_set_exec_cb(&fade, set_boot_content_opacity);
    lv_anim_set_values(&fade, LV_OPA_TRANSP, LV_OPA_COVER);
    lv_anim_set_delay(&fade, 30);
    lv_anim_set_duration(&fade, 230);
    lv_anim_set_reverse_delay(&fade, 650);
    lv_anim_set_reverse_duration(&fade, 260);
    lv_anim_set_path_cb(&fade, lv_anim_path_ease_in_out);
    lv_anim_start(&fade);
}

extern "C" void moto_nav_ui_show_power_off_screen(void) {
    if(ui.screen == nullptr) return;
    if(ui.page_dots_timer != nullptr) {
        lv_timer_delete(ui.page_dots_timer);
        ui.page_dots_timer = nullptr;
    }
    if(ui.nav_route_motion_timer != nullptr) {
        lv_timer_delete(ui.nav_route_motion_timer);
        ui.nav_route_motion_timer = nullptr;
    }
    if(ui.nav_lifecycle_timer != nullptr) {
        lv_timer_delete(ui.nav_lifecycle_timer);
        ui.nav_lifecycle_timer = nullptr;
    }
    if(ui.nav_success_timer != nullptr) {
        lv_timer_delete(ui.nav_success_timer);
        ui.nav_success_timer = nullptr;
    }

    lv_obj_clean(ui.screen);
    lv_obj_set_style_bg_color(ui.screen, LV_COLOR_MAKE(0x00, 0x00, 0x00), 0);
    lv_obj_set_style_bg_opa(ui.screen, LV_OPA_COVER, 0);

    lv_obj_t *brand = make_label(ui.screen, &lv_font_montserrat_48,
                                 LV_COLOR_MAKE(0xFF, 0xFF, 0xFF), "MOTO");
    lv_obj_set_style_text_letter_space(brand, px(4), 0);
    lv_obj_set_style_text_outline_stroke_color(
        brand, LV_COLOR_MAKE(0xFF, 0xFF, 0xFF), 0);
    lv_obj_set_style_text_outline_stroke_width(brand, px(2), 0);
    lv_obj_set_style_text_outline_stroke_opa(brand, LV_OPA_COVER, 0);
    lv_obj_align(brand, LV_ALIGN_CENTER, 0, px(-18));

    lv_obj_t *status = make_label(ui.screen, &moto_font_cn_16,
                                  LV_COLOR_MAKE(0xFF, 0xFF, 0xFF),
                                  "关机中");
    lv_obj_set_style_text_letter_space(status, 0, 0);
    lv_obj_align(status, LV_ALIGN_CENTER, 0, px(35));
}

extern "C" void moto_nav_ui_create(void) {
    reset_ui_state();
    ui.screen = lv_screen_active();
    lv_obj_clean(ui.screen);
    lv_obj_remove_flag(ui.screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(ui.screen, kBlack, 0);
    lv_obj_set_style_bg_opa(ui.screen, LV_OPA_COVER, 0);
    lv_obj_add_event_cb(ui.screen, gesture_event, LV_EVENT_GESTURE, nullptr);
    for(int i = 0; i < MOTO_UI_PAGE_COUNT; ++i) {
        ui.pages[i] = make_layer(ui.screen);
        lv_obj_add_flag(ui.pages[i], LV_OBJ_FLAG_GESTURE_BUBBLE);
    }
    create_navigation_page();
    create_weather_page();
    create_compass_page();
    create_music_page();
    create_altitude_view();
    create_connect_page();
    create_page_dots();
    // Press events are delivered to the topmost object under the finger, not
    // necessarily to its page. Register once across the finished tree so any
    // touch reliably wakes the dots, including the map and music controls.
    install_interaction_wake(ui.screen);

    moto_music_state_t initial_music = {
        "APPLE MUSIC", "夜骑", "手机正在播放", 1, 1, 0, 0,
    };
    moto_nav_ui_set_music_state(&initial_music);

    moto_ui_state_t initial{};
    initial.mode = MOTO_UI_ACQUIRING_FIX;
    initial.page = MOTO_UI_PAGE_NAVIGATION;
    initial.maneuver = MOTO_MANEUVER_STRAIGHT;
    initial.traffic = MOTO_TRAFFIC_UNKNOWN;
    moto_nav_ui_set_state(&initial);
    show_page(MOTO_UI_PAGE_NAVIGATION, true);
}

extern "C" void moto_nav_ui_set_state(const moto_ui_state_t *state) {
    if(state == nullptr || ui.screen == nullptr) return;
    // The connection page is local to the screen: navigation snapshots arrive
    // many times a second and must not pull the rider out of a scan or a
    // half-typed passphrase. Leaving it stays a deliberate swipe.
    if(ui.page != MOTO_UI_PAGE_CONNECT) show_page(state->page);
    // The fourth page shows the altitude instrument when the phone reports a
    // reading, and falls back to the music player otherwise.
    set_altitude_mode(state->has_altitude != 0);
    // Hidden pages do not need to be invalidated. Page changes immediately
    // apply a fresh snapshot through PhoneNavBridge, so this keeps every page
    // correct while avoiding three full page redraws per navigation update.
    switch(ui.page) {
        case MOTO_UI_PAGE_NAVIGATION: update_navigation(state); break;
        // The weather page is driven by moto_nav_ui_set_weather_state, not by
        // the navigation snapshot, so a page change must not clobber it.
        case MOTO_UI_PAGE_WEATHER: break;
        case MOTO_UI_PAGE_COMPASS: update_compass(state); break;
        case MOTO_UI_PAGE_MUSIC:
            if(ui.altitude_mode) update_altitude_view(state);
            break;
        // The connection page is fed by the network module, not by navigation
        // snapshots, so a page change must leave it untouched.
        case MOTO_UI_PAGE_CONNECT: break;
        case MOTO_UI_PAGE_COUNT: break;
    }
}

extern "C" void moto_nav_ui_set_motion_state(const moto_ui_state_t *state) {
    if(state == nullptr || ui.screen == nullptr || state->page != ui.page) return;
    // QMI8658 samples arrive at high frequency. Only the route polyline or
    // compass rose actually changes with yaw; labels, arcs and hidden pages
    // remain untouched so LVGL submits a small, bounded dirty region.
    if(ui.page == MOTO_UI_PAGE_NAVIGATION) {
        update_building_geometry(state);
        update_road_geometry(state);
        update_route_geometry(state);
    } else if(ui.page == MOTO_UI_PAGE_COMPASS) {
        update_compass(state);
    }
}

extern "C" void moto_nav_ui_set_phone_connection(
    moto_ui_phone_connection_t connection) {
    if(ui.screen == nullptr || connection < MOTO_UI_PHONE_OFFLINE ||
       connection > MOTO_UI_PHONE_ONLINE) {
        return;
    }
    if(ui.phone_connection == connection) return;
    const bool became_online =
        connection == MOTO_UI_PHONE_ONLINE &&
        ui.phone_connection != MOTO_UI_PHONE_ONLINE;
    ui.phone_connection = connection;
    if(became_online) {
        ui.lifecycle_success_active = true;
        if(ui.nav_success_timer != nullptr) {
            lv_timer_set_period(ui.nav_success_timer,
                                kConnectionSuccessHoldMs);
            lv_timer_reset(ui.nav_success_timer);
            lv_timer_resume(ui.nav_success_timer);
        }
    } else if(connection != MOTO_UI_PHONE_ONLINE) {
        ui.lifecycle_success_active = false;
        if(ui.nav_success_timer != nullptr) {
            lv_timer_pause(ui.nav_success_timer);
        }
    }
    refresh_lifecycle();
}

extern "C" void moto_nav_ui_set_reduce_motion(uint8_t reduce_motion) {
    ui.reduce_motion = reduce_motion != 0;
    if(ui.nav_lifecycle_timer != nullptr) {
        if(ui.reduce_motion) {
            lv_timer_pause(ui.nav_lifecycle_timer);
        } else {
            lv_timer_resume(ui.nav_lifecycle_timer);
        }
    }
    refresh_lifecycle();
}

extern "C" void moto_nav_ui_set_page(moto_ui_page_t page) {
    if(ui.screen != nullptr) show_page(page, true);
}

extern "C" moto_ui_page_t moto_nav_ui_get_page(void) {
    return ui.page;
}

extern "C" void moto_nav_ui_step_page(int direction) {
    if(ui.screen != nullptr) step_page(direction);
}

extern "C" void moto_nav_ui_set_page_change_callback(
    moto_page_change_callback_t callback, void *context) {
    ui.page_callback = callback;
    ui.page_callback_context = context;
}

extern "C" void moto_nav_ui_set_music_state(const moto_music_state_t *state) {
    if(state == nullptr || ui.screen == nullptr) return;
    ui.music = *state;
    copy_text(ui.music_source_text, sizeof(ui.music_source_text),
              state->source_name, "手机媒体");
    copy_text(ui.music_title_text, sizeof(ui.music_title_text),
              state->track_title, "--");
    copy_text(ui.music_artist_text, sizeof(ui.music_artist_text),
              state->artist_name, "--");
    ui.music.source_name = ui.music_source_text;
    ui.music.track_title = ui.music_title_text;
    ui.music.artist_name = ui.music_artist_text;
    update_music_view();
}

extern "C" void moto_nav_ui_set_music_page_enabled(uint8_t enabled) {
    if(ui.screen == nullptr) return;
    ui.music_page_enabled = enabled != 0;
    // The page stays reachable while it hosts the altitude instrument.
    if(!page_available(MOTO_UI_PAGE_MUSIC) && ui.page == MOTO_UI_PAGE_MUSIC) {
        show_page(MOTO_UI_PAGE_NAVIGATION, true);
    }
    update_page_dots();
}

extern "C" void moto_nav_ui_set_weather_state(
    const moto_weather_state_t *state) {
    if(state == nullptr || ui.screen == nullptr) return;
    update_weather(state);
}

extern "C" void moto_nav_ui_set_altitude_page_enabled(uint8_t enabled) {
    if(ui.screen == nullptr) return;
    ui.altitude_page_enabled = enabled != 0;
    if(!page_available(MOTO_UI_PAGE_MUSIC) && ui.page == MOTO_UI_PAGE_MUSIC) {
        show_page(MOTO_UI_PAGE_NAVIGATION, true);
    }
    update_page_dots();
}

extern "C" void moto_nav_ui_set_music_command_callback(
    moto_music_command_callback_t callback, void *context) {
    ui.music_callback = callback;
    ui.music_callback_context = context;
}

extern "C" void moto_nav_ui_set_demo_active(uint8_t enabled) {
    ui.demo_active = enabled != 0;
    refresh_lifecycle();
}

extern "C" void moto_nav_ui_set_demo_change_callback(
    moto_demo_change_callback_t callback, void *context) {
    ui.demo_callback = callback;
    ui.demo_callback_context = context;
}
