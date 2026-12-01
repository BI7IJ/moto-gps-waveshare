#include <cstdint>
#include <cstdio>
#include <new>

#include "ble_nav_transport_nimble.h"
#include "board_port.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "moto_nav_presenter.hpp"
#include "moto_nav_ui.h"
#include "motion_heading_sensor.h"
#include "phone_nav_bridge.h"
#include "task_psram.h"
#include "wifi_weather.h"

namespace {
constexpr char kTag[] = "moto_gps";
constexpr std::uint64_t kPowerHoldMs = 3'000;
// BOOT is deliberately a short-press-only key for now. Long press and double
// press are reserved: they log but do not change the page.
constexpr std::uint64_t kBootShortPressMinMs = 30;
constexpr std::uint64_t kBootShortPressMaxMs = 800;
constexpr std::uint64_t kBootPollMs = 10;

moto::ble::AckStatus receive_phone_message(
    const moto::ble::ReassembledMessage& message, void* context) {
  return static_cast<PhoneNavBridge*>(context)->on_message(message);
}

void update_phone_link(bool active, void* context) {
  static_cast<PhoneNavBridge*>(context)->on_link_state(active);
  // The connection page mirrors the same state so a rider can see whether the
  // phone is attached without opening the App. This runs on the BLE worker,
  // hence the LVGL lock.
  if (board_port_lock(500)) {
    moto_nav_ui_set_ble_link(active ? MOTO_UI_LINK_READY : MOTO_UI_LINK_IDLE,
                             "MOTO GPS",
                             active ? "手机已连接" : "等待手机连接");
    board_port_unlock();
  }
}

// Turns a finished scan into the page's flat list. Called from the NimBLE host
// task, so the LVGL lock is taken here rather than at the call site.
void ble_scan_complete(const BleScanResult* results, std::size_t count,
                       void* /*context*/) {
  moto_ui_ble_list_t list = {};
  for (std::size_t index = 0;
       index < count && index < MOTO_UI_BLE_LIST_CAPACITY; ++index) {
    std::snprintf(list.entries[index].name, sizeof(list.entries[index].name),
                  "%s", results[index].name);
    list.entries[index].rssi = results[index].rssi;
    ++list.count;
  }
  list.scanning = 0;
  if (board_port_lock(1'000)) {
    moto_nav_ui_set_ble_list(&list);
    board_port_unlock();
  }
}

// Page taps land here on the LVGL task, so nothing may block: WiFi work is
// queued to the network task and the BLE work is posted to the NimBLE task.
void connect_action(moto_connect_action_t action, const char* ssid,
                    const char* password, void* context) {
  auto* transport = static_cast<BleNavTransport*>(context);
  switch (action) {
    case MOTO_CONNECT_SCAN_WIFI:
      wifi_link_scan();
      break;
    case MOTO_CONNECT_WIFI_CONNECT:
      wifi_link_connect(ssid, password);
      break;
    case MOTO_CONNECT_WIFI_FORGET:
      wifi_link_forget();
      break;
    case MOTO_CONNECT_SCAN_BLE: {
      // Clear the previous result immediately; a scan takes four seconds and
      // stale names would look like finds that are no longer there.
      moto_ui_ble_list_t scanning = {};
      scanning.scanning = 1;
      moto_nav_ui_set_ble_list(&scanning);
      if (transport != nullptr) transport->request_scan(4'000);
      break;
    }
    case MOTO_CONNECT_BLE_DISCONNECT:
      if (transport != nullptr) transport->request_disconnect();
      break;
  }
}

void update_motion_heading(float heading_rate_dps, std::uint64_t sample_ms,
                           void* context) {
  static_cast<PhoneNavBridge*>(context)->on_imu_sample(heading_rate_dps,
                                                       sample_ms);
}

void demo_tick_task(void* context) {
  auto* bridge = static_cast<PhoneNavBridge*>(context);
  while (true) {
    const auto now_ms = static_cast<std::uint64_t>(esp_timer_get_time()) /
                        1'000U;
    bridge->update_demo(now_ms);
    // Match the display and route interpolation at 40 Hz. Keeping all three
    // clocks phase-compatible avoids periodic long frame gaps.
    vTaskDelay(pdMS_TO_TICKS(25));
  }
}

void power_button_task(void*) {
  std::uint64_t pressed_since_ms = 0;
  // The AXP2101 needs roughly a one-second press to power the board on, so
  // the task usually starts while the user is still holding PWR. Arm the
  // hold-to-shutdown detector only after the line has been seen low once;
  // otherwise the tail of the power-on press is counted as a new 3-second
  // hold and the freshly booted unit switches itself off.
  bool released_once = false;
  while (true) {
    const std::uint64_t now_ms =
        static_cast<std::uint64_t>(esp_timer_get_time()) / 1'000U;
    // A wedged QSPI driver leaves the panel on its last frame forever while
    // every other task keeps running: the watch is alive but unusable, and the
    // only way out used to be a manual power cycle. Rebooting costs a few
    // seconds and a redraw; a dead screen costs the ride.
    if (now_ms > 20'000U && board_port_display_wedged()) {
      ESP_LOGE(kTag, "panel flush stuck for over 3 s; restarting to recover");
      vTaskDelay(pdMS_TO_TICKS(200));
      esp_restart();
    }
    if (!board_port_power_button_pressed()) {
      if (!released_once) {
        released_once = true;
        ESP_LOGI(kTag, "PWR ready: button released, hold detection armed");
      }
      pressed_since_ms = 0;
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    if (!released_once) {
      // Startup press still in progress; do not start the hold timer.
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    if (pressed_since_ms == 0) {
      pressed_since_ms = now_ms;
      ESP_LOGI(kTag, "PWR press started");
    } else if (now_ms - pressed_since_ms >= kPowerHoldMs) {
      ESP_LOGI(kTag, "PWR held for 3 seconds; requesting shutdown");
      if (board_port_lock(UINT32_MAX)) {
        moto_nav_ui_show_power_off_screen();
        board_port_unlock();
      }
      vTaskDelay(pdMS_TO_TICKS(300));
      const esp_err_t result = board_port_power_off();
      if (result != ESP_OK) {
        ESP_LOGE(kTag, "AXP2101 software power-off failed: %s",
                 esp_err_to_name(result));
      }

      // AXP2101 should remove the switched rails here. If this particular
      // board remains alive while USB is attached, blank the panel and enter
      // deep sleep after key release. GPIO3 high wakes it on the next press.
      vTaskDelay(pdMS_TO_TICKS(500));
      while (board_port_power_button_pressed()) {
        vTaskDelay(pdMS_TO_TICKS(20));
      }
      ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(
          1ULL << 3, ESP_EXT1_WAKEUP_ANY_HIGH));
      esp_deep_sleep_start();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void boot_button_task(void*) {
  // Ignore a BOOT key already held at power-on: the same line is the ROM
  // strap pin, so a press spanning reset belongs to the boot flow, not to
  // the pager. Arm detection only after the line has been seen released.
  bool released_once = false;
  bool pressed = false;
  std::uint64_t pressed_since_ms = 0;
  while (true) {
    const std::uint64_t now_ms =
        static_cast<std::uint64_t>(esp_timer_get_time()) / 1'000U;
    if (!board_port_boot_button_pressed()) {
      released_once = true;
      if (pressed) {
        const std::uint64_t held_ms = now_ms - pressed_since_ms;
        pressed = false;
        if (held_ms < kBootShortPressMinMs) {
          ESP_LOGI(kTag, "BOOT tap ignored: %u ms glitch",
                   static_cast<unsigned>(held_ms));
        } else if (held_ms <= kBootShortPressMaxMs) {
          ESP_LOGI(kTag, "BOOT short press %u ms; next page",
                   static_cast<unsigned>(held_ms));
          if (board_port_lock(UINT32_MAX)) {
            moto_nav_ui_step_page(1);
            board_port_unlock();
          } else {
            ESP_LOGW(kTag, "BOOT page turn skipped: LVGL lock unavailable");
          }
        } else {
          // Reserved for a future action; do not turn the page on a long hold.
          ESP_LOGI(kTag, "BOOT held %u ms; long press unassigned",
                   static_cast<unsigned>(held_ms));
        }
      }
      vTaskDelay(pdMS_TO_TICKS(kBootPollMs));
      continue;
    }
    if (!released_once) {
      vTaskDelay(pdMS_TO_TICKS(kBootPollMs));
      continue;
    }
    if (!pressed) {
      pressed = true;
      pressed_since_ms = now_ms;
    }
    vTaskDelay(pdMS_TO_TICKS(kBootPollMs));
  }
}
} // namespace

extern "C" void app_main(void) {
  static_assert(MOTO_DISPLAY_WIDTH == MOTO_UI_CANVAS_WIDTH &&
                    MOTO_DISPLAY_HEIGHT == MOTO_UI_CANVAS_HEIGHT,
                "The board and shared UI canvas must have one resolution");
  static_assert(LV_COLOR_DEPTH == MOTO_DISPLAY_BITS_PER_PIXEL,
                "Firmware and Web must both build the shared UI as RGB565");

  ESP_LOGI(kTag, "starting %dx%d RGB565 firmware target",
           MOTO_DISPLAY_WIDTH, MOTO_DISPLAY_HEIGHT);

  // The network stack goes in before the display and BLE: its default event
  // loop needs a contiguous 2.3 KiB internal block that no longer exists once
  // LVGL and the BLE controller have fragmented the 116 KiB internal heap.
  wifi_weather_log_memory("boot");
  const esp_err_t weather_prepare = wifi_weather_prepare();
  if (weather_prepare != ESP_OK) {
    ESP_LOGW(kTag, "network stack could not be prepared: %s",
             esp_err_to_name(weather_prepare));
  }

  const esp_err_t init_result = board_port_init();
  if (init_result != ESP_OK) {
    ESP_LOGE(kTag, "board initialization stopped before shared UI startup: %s",
             esp_err_to_name(init_result));
    vTaskDelete(nullptr);
    return;
  }
  wifi_weather_log_memory("after display init");

  lv_display_t *const display = board_port_get_display();
  if (display == nullptr) {
    ESP_LOGE(kTag, "board port returned no LVGL display");
    vTaskDelete(nullptr);
    return;
  }

  if (lv_display_get_horizontal_resolution(display) != MOTO_DISPLAY_WIDTH ||
      lv_display_get_vertical_resolution(display) != MOTO_DISPLAY_HEIGHT ||
      lv_display_get_color_format(display) != LV_COLOR_FORMAT_RGB565) {
    ESP_LOGE(kTag, "board display violates the shared RGB565 portability "
                   "contract");
    vTaskDelete(nullptr);
    return;
  }

  if (!board_port_lock(UINT32_MAX)) {
    ESP_LOGE(kTag, "could not acquire LVGL lock");
    vTaskDelete(nullptr);
    return;
  }

  moto_nav_ui_show_boot_screen();
  // Commit the deliberately black first animation frame while the physical
  // panel is still hidden, then reveal it.  This removes the white frame that
  // used to leak from LVGL's default startup screen.
  lv_refr_now(display);
  const esp_err_t reveal_result = board_port_reveal_display();
  if (reveal_result != ESP_OK) {
    ESP_LOGE(kTag, "could not reveal boot animation: %s",
             esp_err_to_name(reveal_result));
  }
  board_port_unlock();

  // Give the display worker enough time to commit the monochrome power-on
  // frame before constructing the full production UI.
  vTaskDelay(pdMS_TO_TICKS(1'250));

  if (!board_port_lock(UINT32_MAX)) {
    ESP_LOGE(kTag, "could not reacquire LVGL lock after boot screen");
    vTaskDelete(nullptr);
    return;
  }

  // The nav bridge retains two full snapshots plus the BLE reassembly buffers.
  // At 18 KiB it is the largest internal-RAM object the application owns, and
  // internal RAM is the one resource the BLE controller and the WiFi driver
  // fight over. Both it and the initial snapshot live in PSRAM; every use below
  // goes through a reference, so the rest of app_main is unchanged.
  void *const bridge_storage =
      heap_caps_malloc(sizeof(PhoneNavBridge), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  void *const snapshot_storage = heap_caps_malloc(
      sizeof(moto::nav::NavSnapshot), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (bridge_storage == nullptr || snapshot_storage == nullptr) {
    ESP_LOGE(kTag, "PSRAM storage for nav state is unavailable");
    vTaskDelete(nullptr);
    return;
  }

  moto_nav_ui_create();
  static moto::nav::NavPresenter presenter;
  PhoneNavBridge &phone_bridge = *new (bridge_storage) PhoneNavBridge(presenter);
  static BleNavTransport transport;
  // NavSnapshot contains the complete bounded roads/buildings window and is
  // several kilobytes.  A temporary here inflates app_main's stack frame for
  // the entire display/BSP startup call chain, which can trip the FreeRTOS
  // main-task canary before this line is even reached.  The immutable initial
  // state therefore lives in PSRAM for the whole run.
  const moto::nav::NavSnapshot &initial_snapshot =
      *new (snapshot_storage) moto::nav::NavSnapshot{};
  presenter.update(initial_snapshot);
  presenter.apply_to_lvgl();
  moto_nav_ui_set_music_page_enabled(0);
  phone_bridge.install_ui_callbacks();
  // The connection page is wired before the radios start so an early tap is
  // answered rather than silently ignored.
  moto_nav_ui_set_connect_callback(connect_action, &transport);
  moto_nav_ui_set_ble_link(MOTO_UI_LINK_IDLE, "MOTO GPS", "等待手机连接");
  board_port_unlock();

  if (!phone_bridge.start_renderer()) {
    ESP_LOGE(kTag, "UI renderer startup failed; BLE was not started");
    vTaskDelete(nullptr);
    return;
  }

  phone_bridge.set_sender(BleNavTransport::send_from_bridge, &transport);
  transport.set_callbacks(receive_phone_message, update_phone_link,
                          &phone_bridge);
  transport.set_scan_callback(ble_scan_complete, nullptr);
  const esp_err_t ble_result = transport.start();
  if (ble_result != ESP_OK) {
    ESP_LOGE(kTag, "BLE startup failed; display remains in offline mode: %s",
             esp_err_to_name(ble_result));
  }
  wifi_weather_log_memory("after BLE start");

  static MotionHeadingSensor motion_sensor;
  const esp_err_t motion_result = motion_sensor.start(update_motion_heading,
                                                      &phone_bridge);
  if (motion_result != ESP_OK) {
    ESP_LOGW(kTag, "QMI8658 heading assist could not start: %s",
             esp_err_to_name(motion_result));
  }

  // Weather is device-sourced: the round screen owns its own hotspot link and
  // never depends on the phone, so the page keeps working with the BLE link
  // idle or absent.
  wifi_weather_log_memory("before weather start");
  const esp_err_t weather_result = wifi_weather_start();
  if (weather_result != ESP_OK) {
    ESP_LOGW(kTag, "weather link could not start; page stays at placeholders");
  }

  // Demo generation fills the retained snapshot in place, but geometry and
  // LVGL projection still use deeper C++ call frames than a trivial task.
  // The 6 KiB stack survived manual demos only because they were short; with
  // the watchdog auto-enabling the fallback for a whole ride, 6 KiB overflows
  // on the first deep projection. Double it; the stack lives in PSRAM, so
  // internal RAM stays available to the radio drivers.
  if (create_task_in_psram(demo_tick_task, "moto_demo", 12'288, &phone_bridge,
                           2) == nullptr) {
    ESP_LOGW(kTag, "navigation demo task could not start");
  }
  if (create_task_in_psram(power_button_task, "moto_power", 3'072, nullptr, 3) ==
      nullptr) {
    ESP_LOGW(kTag, "PWR long-hold task could not start");
  }
  // The BOOT handler turns the page inline, so it inherits the full
  // page-changed -> navigation present -> map projection call chain. With the
  // demo fallback running that chain overflowed the original 2 KiB stack on
  // the first short press. Match the demo renderer's PSRAM-backed stack.
  if (create_task_in_psram(boot_button_task, "moto_boot", 12'288, nullptr, 3) ==
      nullptr) {
    ESP_LOGW(kTag, "BOOT short-press task could not start");
  }

  ESP_LOGI(kTag,
           "iPhone BLE + QMI heading -> NavPresenter -> shared LVGL running");
  vTaskDelete(nullptr);
}
