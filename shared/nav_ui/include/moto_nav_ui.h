#pragma once

#include <stdint.h>

#define MOTO_UI_ROUTE_POINT_CAPACITY 24
#define MOTO_UI_ROAD_POINT_CAPACITY 192
#define MOTO_UI_ROAD_POLYLINE_CAPACITY 24
#define MOTO_UI_BUILDING_POINT_CAPACITY 128
#define MOTO_UI_BUILDING_FOOTPRINT_CAPACITY 16
#define MOTO_UI_CANVAS_WIDTH 466
#define MOTO_UI_CANVAS_HEIGHT 466

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTO_UI_ACQUIRING_FIX = 0,
    MOTO_UI_NAVIGATING,
    MOTO_UI_REROUTING,
    MOTO_UI_OFFLINE,
    MOTO_UI_ARRIVED,
} moto_ui_mode_t;

/**
 * Phone transport lifecycle is deliberately independent from internet
 * availability.  A phone can remain paired while its mobile network is
 * offline, so the empty navigation page must never infer BLE state from the
 * route provider's online flag.
 */
typedef enum {
    MOTO_UI_PHONE_OFFLINE = 0,
    MOTO_UI_PHONE_CONNECTING,
    MOTO_UI_PHONE_ONLINE,
} moto_ui_phone_connection_t;

typedef enum {
    MOTO_MANEUVER_STRAIGHT = 0,
    MOTO_MANEUVER_LEFT,
    MOTO_MANEUVER_RIGHT,
    MOTO_MANEUVER_SLIGHT_LEFT,
    MOTO_MANEUVER_SLIGHT_RIGHT,
    MOTO_MANEUVER_UTURN,
    MOTO_MANEUVER_ROUNDABOUT,
    MOTO_MANEUVER_ARRIVE,
} moto_maneuver_t;

typedef enum {
    MOTO_TRAFFIC_UNKNOWN = 0,
    MOTO_TRAFFIC_CLEAR,
    MOTO_TRAFFIC_SLOW,
    MOTO_TRAFFIC_CONGESTED,
    MOTO_TRAFFIC_SEVERE,
} moto_traffic_t;

typedef enum {
    MOTO_UI_PAGE_NAVIGATION = 0,
    /* Weather takes the second slot, which the standalone speedometer used to
       occupy. The live speed is still rendered on the compass page, so nothing
       was lost; the page order is now the order a rider actually consults. */
    MOTO_UI_PAGE_WEATHER,
    MOTO_UI_PAGE_COMPASS,
    MOTO_UI_PAGE_MUSIC,
    /* On-device network setup. The page lists nearby WiFi access points, takes
       the passphrase on a built-in keyboard, and mirrors the BLE link state so
       a rider never has to open the phone to find out why nothing connects. */
    MOTO_UI_PAGE_CONNECT,
    MOTO_UI_PAGE_COUNT,
} moto_ui_page_t;

typedef enum {
    MOTO_MUSIC_PREVIOUS = 0,
    MOTO_MUSIC_TOGGLE_PLAYBACK,
    MOTO_MUSIC_NEXT,
    MOTO_MUSIC_LIKE,
} moto_music_command_t;

typedef struct {
    /* Native pixel coordinates in the single 466 x 466 shared canvas. */
    int16_t x;
    int16_t y;
} moto_ui_point_t;

/**
 * A span inside moto_ui_state_t::road_points. Background roads are kept as
 * separate polylines so unrelated streets are never joined by a fake line.
 */
typedef struct {
    uint8_t first_point_index;
    uint8_t point_count;
    uint8_t road_class;
} moto_ui_polyline_span_t;

typedef struct {
    uint8_t first_point_index;
    uint8_t point_count;
    uint8_t building_class;
} moto_ui_building_span_t;

typedef struct {
    const char *source_name;
    const char *track_title;
    const char *artist_name;
    uint8_t connected;
    uint8_t playing;
    uint8_t like_available;
    uint8_t liked;
} moto_music_state_t;

typedef void (*moto_music_command_callback_t)(moto_music_command_t command,
                                               void *context);
typedef void (*moto_page_change_callback_t)(moto_ui_page_t page,
                                             void *context);
typedef void (*moto_demo_change_callback_t)(uint8_t enabled,
                                             void *context);

typedef struct {
    moto_ui_page_t page;
    moto_ui_mode_t mode;
    moto_maneuver_t maneuver;
    moto_traffic_t traffic;
    uint32_t distance_to_maneuver_m;
    uint32_t remaining_distance_m;
    uint32_t remaining_time_s;
    uint8_t route_progress_percent;
    uint8_t gps_accuracy_m;
    uint8_t online;
    uint8_t has_destination;
    uint8_t route_request_in_flight;
    /* Geometry identity, used only to distinguish a reroute/map replacement
       from ordinary high-rate heading and position motion. */
    uint32_t route_identity;
    uint32_t route_generation;
    uint32_t map_scene_revision;
    uint16_t speed_kph;
    uint16_t speed_limit_kph;
    uint16_t heading_deg;
    /* Altitude is phone-sourced: the round screen has no barometer and no
       GNSS. When has_altitude is 0 the altitude view stays in its waiting
       state instead of showing a fabricated number. */
    uint8_t has_altitude;
    int16_t altitude_m;
    uint16_t ascent_m;
    uint16_t descent_m;
    uint8_t route_point_count;
    moto_ui_point_t route_points[MOTO_UI_ROUTE_POINT_CAPACITY];
    uint8_t road_point_count;
    moto_ui_point_t road_points[MOTO_UI_ROAD_POINT_CAPACITY];
    uint8_t road_polyline_count;
    moto_ui_polyline_span_t
        road_polylines[MOTO_UI_ROAD_POLYLINE_CAPACITY];
    uint8_t building_point_count;
    moto_ui_point_t building_points[MOTO_UI_BUILDING_POINT_CAPACITY];
    uint8_t building_footprint_count;
    moto_ui_building_span_t
        building_footprints[MOTO_UI_BUILDING_FOOTPRINT_CAPACITY];
    const char *road_name;
    const char *next_road_name;
} moto_ui_state_t;

typedef struct {
    /* 0 until a live reading has been received; the page then renders "--"
       rather than inventing a temperature. */
    uint8_t valid;
    /* 0 when the last fetch failed or WiFi is down. The page keeps the last
       good reading visible and only the staleness line changes. */
    uint8_t online;
    int16_t temperature_c;
    /* Today's high and low, drawn either side of the current reading. Both are
       0 until the daily forecast arrives, and the page then shows "--". */
    int16_t temperature_max_c;
    int16_t temperature_min_c;
    uint16_t humidity_percent;
    uint8_t wind_power;
    /* Wind speed in metres per second, rounded. 0 is a valid reading (calm), so
       the page keys the placeholder off `valid` instead of the value. */
    uint8_t wind_speed_mps;
    /* Minutes since the last successful fetch, saturating at 255. */
    uint8_t age_minutes;
    const char *city;
    const char *condition;
    const char *wind_direction;
    const char *status;
} moto_weather_state_t;

void moto_nav_ui_create(void);
/** Draw the monochrome power-on wordmark before the full UI is created. */
void moto_nav_ui_show_boot_screen(void);
/** Draw the final monochrome frame before the PMIC removes power. */
void moto_nav_ui_show_power_off_screen(void);
void moto_nav_ui_set_state(const moto_ui_state_t *state);
/** Apply only high-rate route/heading motion to the currently visible page. */
void moto_nav_ui_set_motion_state(const moto_ui_state_t *state);
/** Drive the full-screen connection/ready lifecycle on the navigation page. */
void moto_nav_ui_set_phone_connection(
    moto_ui_phone_connection_t connection);
void moto_nav_ui_set_reduce_motion(uint8_t reduce_motion);
void moto_nav_ui_set_page(moto_ui_page_t page);
moto_ui_page_t moto_nav_ui_get_page(void);
/**
 * Move the pager one reachable page forward (direction > 0) or backward.
 * Uses the same wrap-around and hidden-page skipping as a touch swipe, and
 * dispatches through the page-change callback so the phone stays in sync.
 * A caller outside the LVGL task must hold the board's LVGL lock.
 */
void moto_nav_ui_step_page(int direction);
void moto_nav_ui_set_page_change_callback(
    moto_page_change_callback_t callback,
    void *context);
void moto_nav_ui_set_music_state(const moto_music_state_t *state);
void moto_nav_ui_set_music_page_enabled(uint8_t enabled);

/**
 * Feed the weather page. The caller owns the strings, which are copied into
 * the LVGL labels, so a stack buffer is fine. Passing NULL is a no-op; pass a
 * zeroed state with valid = 0 to show the "--" waiting layout.
 */
void moto_nav_ui_set_weather_state(const moto_weather_state_t *state);

/* ------------------------------------------------------------------------- */
/* On-device connection setup (page 5)                                        */
/* ------------------------------------------------------------------------- */

#define MOTO_UI_WIFI_SSID_CAPACITY 33
#define MOTO_UI_BLE_NAME_CAPACITY 24
#define MOTO_UI_WIFI_LIST_CAPACITY 10
#define MOTO_UI_BLE_LIST_CAPACITY 8
#define MOTO_UI_PASSPHRASE_CAPACITY 64

typedef enum {
    MOTO_UI_LINK_IDLE = 0,
    /* A scan or an association attempt is in flight. */
    MOTO_UI_LINK_WORKING,
    MOTO_UI_LINK_READY,
    MOTO_UI_LINK_FAILED,
} moto_ui_link_state_t;

typedef struct {
    char ssid[MOTO_UI_WIFI_SSID_CAPACITY];
    int8_t rssi;
    uint8_t secure;
} moto_ui_wifi_entry_t;

typedef struct {
    uint8_t scanning;
    uint8_t count;
    moto_ui_wifi_entry_t entries[MOTO_UI_WIFI_LIST_CAPACITY];
} moto_ui_wifi_list_t;

typedef struct {
    char name[MOTO_UI_BLE_NAME_CAPACITY];
    int8_t rssi;
} moto_ui_ble_entry_t;

typedef struct {
    uint8_t scanning;
    uint8_t count;
    moto_ui_ble_entry_t entries[MOTO_UI_BLE_LIST_CAPACITY];
} moto_ui_ble_list_t;

/**
 * The page renders one status line, refreshed from two owners: the ESP32
 * network module (WiFi) and the BLE transport. See the two setters below.
 */

typedef enum {
    /* Scan for access points; ssid and password are NULL. */
    MOTO_CONNECT_SCAN_WIFI = 0,
    /* Join the network in ssid using password (may be an empty string). */
    MOTO_CONNECT_WIFI_CONNECT,
    /* Drop the link and erase the stored passphrase. ssid may be NULL. */
    MOTO_CONNECT_WIFI_FORGET,
    /* Scan for nearby BLE advertisers. */
    MOTO_CONNECT_SCAN_BLE,
    /* Drop the current BLE peer; the screen resumes advertising. */
    MOTO_CONNECT_BLE_DISCONNECT,
} moto_connect_action_t;

/**
 * Invoked on the LVGL task, so the implementation must not block: queue the
 * work and return. ssid/password are only valid for the duration of the call.
 */
typedef void (*moto_connect_callback_t)(moto_connect_action_t action,
                                        const char *ssid,
                                        const char *password,
                                        void *context);

void moto_nav_ui_set_connect_callback(moto_connect_callback_t callback,
                                      void *context);
/**
 * The WiFi and BLE halves are reported separately because they are owned by
 * different tasks; a weather refresh must never clobber the BLE status line.
 * Strings are copied, so stack buffers are fine.
 */
void moto_nav_ui_set_wifi_link(moto_ui_link_state_t state, const char *ssid,
                               const char *detail);
void moto_nav_ui_set_ble_link(moto_ui_link_state_t state, const char *name,
                              const char *detail);
void moto_nav_ui_set_wifi_list(const moto_ui_wifi_list_t *list);
void moto_nav_ui_set_ble_list(const moto_ui_ble_list_t *list);

/**
 * Makes the fourth page reachable while it renders the altitude instrument.
 * The page itself is shared with the music player; whichever view has data is
 * the one that renders. Keep this 0 until the phone advertises
 * CapabilityAltitude, otherwise a swipe lands on an empty "--" page.
 */
void moto_nav_ui_set_altitude_page_enabled(uint8_t enabled);
void moto_nav_ui_set_music_command_callback(
    moto_music_command_callback_t callback,
    void *context);
/** Mark the production navigation renderer as being fed by demo snapshots. */
void moto_nav_ui_set_demo_active(uint8_t enabled);
/** Long-pressing the navigation page toggles this test-build demo source. */
void moto_nav_ui_set_demo_change_callback(
    moto_demo_change_callback_t callback,
    void *context);

#ifdef __cplusplus
}
#endif
