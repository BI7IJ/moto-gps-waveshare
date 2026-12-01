#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Starts the WiFi weather source.
 *
 * The task joins the phone hotspot configured in menuconfig, resolves the
 * current city through the AMap IP endpoint and then polls the live weather
 * endpoint, pushing every result into the round display's weather page.
 *
 * Returns immediately; all networking happens on its own task. When the SSID
 * or the AMap key is empty the task publishes "未配置热点" and exits, so an
 * unconfigured build still boots into a usable device.
 */
esp_err_t wifi_weather_start(void);

/**
 * Creates the NVS handle, the network stack and the default event loop ahead of
 * the display and BLE bring-up.
 *
 * The default event loop owns a 2.3 KiB task stack that must be contiguous
 * internal RAM. Once LVGL and the BLE controller have carved up the 116 KiB of
 * internal heap, that allocation no longer succeeds even though 20 KiB is still
 * reported free. Running this first gives the loop a clean block; calling it
 * twice is harmless and wifi_weather_start() reuses the result.
 */
esp_err_t wifi_weather_prepare(void);

/**
 * Logs internal and PSRAM headroom. Cheap enough to leave in place and the only
 * way to see why a later allocation fails on this board.
 */
void wifi_weather_log_memory(const char *stage);

/**
 * On-device network setup, driven by the round screen's connection page.
 *
 * All three only enqueue work for the network task and return immediately, so
 * they are safe to call from the LVGL task. Results come back through
 * moto_nav_ui_set_wifi_link() and moto_nav_ui_set_wifi_list().
 *
 * Credentials are persisted in NVS ("moto_net") and take precedence over the
 * menuconfig values, which act as the factory default for a fresh flash.
 */
esp_err_t wifi_link_scan(void);
esp_err_t wifi_link_connect(const char *ssid, const char *password);
/** Drops the link and erases the stored passphrase. */
esp_err_t wifi_link_forget(void);
int wifi_link_is_up(void);

/**
 * Supplies the phone's current position, delivered over BLE, to the weather
 * source. The device has no GNSS of its own, so this is the only way to fetch
 * a forecast for where the rider actually is instead of the hotspot's egress
 * city. The position is remembered with a timestamp and used while it is
 * fresh; once the phone disconnects or the fix goes stale, the weather page
 * falls back to IP-based location.
 *
 * Coordinates are in the system named by \c wgs84: true for a WGS-84 GNSS fix
 * from the BLE LocationFix message, false for the GCJ-02 MapScene/RouteGeometry
 * origin. The forecast is requested in WGS-84; the AMap reverse geocode gets a
 * GCJ-02 point converted from the fix when needed.
 * Safe to call from the BLE callback task.
 */
void wifi_weather_set_phone_position(double latitude, double longitude,
                                     bool wgs84);
/** Clears the phone fix, e.g. when the BLE link drops. */
void wifi_weather_clear_phone_position(void);

#ifdef __cplusplus
}
#endif
